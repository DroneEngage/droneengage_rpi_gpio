#include <iostream>
#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"

#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/localConfigFile.hpp"
#include "gpio_main.hpp"
#include "gpio_facade.hpp"
#include "gpio_driver.hpp"
#include "gpio_idem.hpp"
#if DE_SIM_BUILD
#include "gpio_sim.hpp"
#endif


void de::gpio::CGPIOMain::loopScheduler()
{
    
    while (!m_exit_thread)
    {
        try
        {
            // timer each 10m sec.
            wait_time_nsec (0,10000000);

            m_counter++;

            if (m_caps_advertised)
            {   // each 10 msec: debounced input edges -> CAUSE_INPUT
                pollInputs();
            }

            if ((m_counter%10 ==0) && m_caps_advertised)
            {   // each 100 msec: gpio state keys that changed by any path
                publishPinStateChanges();
            }

            if (m_counter%1000 ==0)
            {   // each 1000 msec
                CGPIO_Facade::getInstance().API_sendGPIOStatus("", true);
            }
            if (m_counter%10000 ==0)
            {   // each 10000 msec
                CGPIO_Facade::getInstance().API_sendGPIOStatus("", false);
                
            }
        }
        catch (int error)
        {

        }
    }

    return ;
}

bool de::gpio::CGPIOMain::init(const std::string& module_key)
{
    m_module_key = module_key;

    m_gpio_driver.init();
    
    m_exit_thread = false;
    m_stopping = false;


    m_scheduler_thread = std::thread{[&](){ loopScheduler(); }};

    
    return true;
}

bool de::gpio::CGPIOMain::uninit()
{
    // refuse new pulses first; the wait below then only drains pulses
    // that were already in flight
    m_stopping = true;

    // a pulse starter holds m_pulse_lock from its m_stopping check to its
    // count bump; taking the lock once pairs the two so the wait below
    // can never miss a pulse admitted just before the flag went up
    {
        std::lock_guard<std::mutex> lock(m_pulse_lock);
    }

    m_exit_thread = true;

    // Wait for the thread to finish
    m_scheduler_thread.join();

    // in-flight pulses still restore their pins before exit
    while (m_pulses_in_flight.load() > 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    return true;
}


// ---------------------------------------------------------------------------
// Phase-3 capabilities (TASK-P3-05).
// gpio.write/read run the same driver calls as GPIO_ACTION PORT_WRITE/READ;
// payload.release pulses the pin named in the "payload_release" config block.
// Legacy GPIO_ACTION handling in gpio_parser.cpp is unchanged, and the
// release pin is reserved from every gpio surface (TASK-EV-PAY).
// ---------------------------------------------------------------------------

void de::gpio::CGPIOMain::setupCapabilities (const std::string& ver)
{
    const std::vector<GPIO> pins = m_gpio_driver.getGPIOStatus();
    const Json_de& jsonConfig = de::CConfigFile::getInstance().GetConfigJSON();

    // DE-0188: only de_mavlink may move the release gate; its module key
    // comes from the top-level "fcb_module_key" config field. Unset = no
    // sender is trusted and the gate stays closed.
    {
        const std::string fcb_key = jsonConfig.value("fcb_module_key", std::string());
        m_interlock.setTrustedSenderKey(fcb_key);
        if (fcb_key.empty())
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                      << "fcb_module_key not set: vehicle events are ignored, payload.release stays refused"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
    }

    // the release pins are parsed first: every configured payload bay
    // reserves its pin from every gpio surface, action and invoke below
    std::string err;
    std::vector<std::string> payload_warnings;
    if (!payloadParseConfig(jsonConfig, pins, m_payload_bays, payload_warnings, err))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "payload_release ignored: " << err << _NORMAL_CONSOLE_TEXT_ << std::endl;
        m_payload_bays.clear();
    }
    for (const std::string& warning : payload_warnings)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "payload_release: " << warning << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    m_reserved_pins.clear();
    m_reserved_pin_keys.clear();
    for (const PAYLOAD_RELEASE_CONFIG& bay : m_payload_bays)
    {
        m_reserved_pins.insert(bay.name);
    }
    for (const GPIO& gpio : pins)
    {
        if (gpioPinIsReserved(gpio, m_reserved_pins))
        {
            m_reserved_pin_keys.insert(gpioStateKey(gpio));
        }
    }

    std::vector<std::string> surface_warnings;
    m_surfaces = gpioBuildSurfaces(jsonConfig.value("pins", Json_de::array()), pins,
                                 m_reserved_pins, surface_warnings);

    std::vector<std::string> adverts;
    Json_de gpio_advert = gpioBuildAdvert(pins, m_surfaces, m_reserved_pins, ver, surface_warnings);
    // PF-02: shrinking keeps "resources" when the per-pin actions alone
    // blow the limit; they go only when even then it does not fit
    const uint shrink = gpioAdvertShrink(gpio_advert, CAP_ADVERT_MAX_BYTES - 256);
    if (shrink > 0)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                  << "gpio advert too large; per-pin actions dropped"
                  << (shrink > 1 ? ", then resources" : "")
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    adverts.push_back(gpio_advert.dump());

    for (const std::string& warning : surface_warnings)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "gpio surface: " << warning << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    if (!m_payload_bays.empty())
    {
        adverts.push_back(payloadBuildAdvert(m_payload_bays, ver).dump());
    }

    CGPIO_Facade& facade = CGPIO_Facade::getInstance();
    if (!facade.setCapabilities(adverts))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "capability advert rejected for ns gpio" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return;
    }

    // D16: persisted actuation cache - a resent invoke after a module
    // restart replays its stored result instead of actuating the pin a
    // second time (the de_common 64-id cache is memory-only)
    {
        const std::string cache_dir = getUnixSocketBaseDir();
        if (!cache_dir.empty())
            m_actuation_cache.load(cache_dir + "/de_gpio_invoke_cache.json");
    }

    facade.onInvoke([this](const std::string& id, const std::string& ns,
                           const std::string& act, const Json_de& params,
                           std::string& err) -> Json_de
    {
        return onCapabilityInvoke(id, ns, act, params, err);
    });

    // attach the pin-change observer before m_caps_advertised so the
    // scheduler cannot start polling inputs in the gap; boot and
    // capability setup stay silent, every later change emits
    // gpio.<pin>.went_on|went_off|changed
    m_gpio_driver.setChangeObserver([this](const PIN_CHANGE& change)
    {
        onPinChange(change);
    });

    m_caps_advertised = true;

    if (!m_payload_bays.empty())
    {
        // armed_pin stays the first bay's pin (frozen state key)
        facade.publishState(PAYLOAD_CAP_NS, {{PAYLOAD_CAP_ARMED_PIN, m_payload_bays.front().name}}, true);
    }
}


/**
 * @brief driver observer: every non-configuration write bumps the pin's
 * generation; edge notifications for surfaced pins and the state publish
 * follow only on a real change. Runs outside the driver lock on the
 * writer's thread.
 */
void de::gpio::CGPIOMain::onPinChange (const PIN_CHANGE& change)
{
#if DE_SIM_BUILD
    // GL-0212: sim build only - a CAUSE_RELEASE write becomes a
    // payload_drop truth row
    de::gpio::CGPIOSim::getInstance().onPinChange(change);
#endif

    // an explicit write during a pulse wins: bump the generation so the
    // pulse skips its restore (the pulse's own writes are CAUSE_PULSE)
    if (change.cause != CAUSE_PULSE)
    {
        std::lock_guard<std::mutex> lock(m_pulse_lock);
        m_pin_gen[change.pin]++;
    }

    if (!change.changed) return;

    const PIN_SURFACE* surface = findSurfaceByPin(change.pin);
    if ((surface != nullptr) && !surface->key.empty() && surface->events)
    {
        for (const std::pair<std::string, Json_de>& ev : gpioEdgeEvents(*surface, change))
        {
            emitGpio(surface->key + "." + ev.first, ev.second);
        }
    }

    publishPinStateChanges();
}


/**
 * @brief fire a gpio.<key>.<verb> event and remember its nonce so the
 * command consumer can drop our own echoes.
 */
void de::gpio::CGPIOMain::emitGpio (const std::string& key_verb, const Json_de& payload)
{
    const std::string nonce =
        CGPIO_Facade::getInstance().fireEvent(GPIO_CAP_NS, key_verb, payload);
    m_emitted_nonces.add(gpioDedupeKey("gpio." + key_verb, nonce));
}


const de::gpio::PIN_SURFACE* de::gpio::CGPIOMain::findSurfaceByPin (const uint pin_number) const
{
    for (const PIN_SURFACE& surface : m_surfaces)
    {
        if (surface.pin_number == pin_number) return &surface;
    }
    return nullptr;
}


const de::gpio::PIN_SURFACE* de::gpio::CGPIOMain::findSurfaceByKey (const std::string& key) const
{
    for (const PIN_SURFACE& surface : m_surfaces)
    {
        if (!surface.key.empty() && surface.key == key) return &surface;
    }
    return nullptr;
}


/**
 * @brief D16: replay-safe actuation. A resend after a module restart
 * finds the persisted result and returns it instead of actuating the
 * pin a second time; only a successful run is recorded, so a failed
 * actuation still retries on a resend.
 */
Json_de de::gpio::CGPIOMain::actuationInvoke (const std::string& id,
                                               const std::function<Json_de()>& run,
                                               std::string& err)
{
    const std::optional<Json_de> hit = m_actuation_cache.find(id);
    if (hit.has_value()) return *hit;

    Json_de result = run();
    if (err.empty()) m_actuation_cache.record(id, result);
    return result;
}


Json_de de::gpio::CGPIOMain::onCapabilityInvoke (const std::string& id, const std::string& ns,
                                                 const std::string& act, const Json_de& params,
                                                 std::string& err)
{
    if (ns == GPIO_CAP_NS && act == GPIO_CAP_ACTION_WRITE)
        return actuationInvoke(id, [this, &params, &err]()
                                { return invokeWrite(params, err); }, err);
    if (ns == GPIO_CAP_NS && act == GPIO_CAP_ACTION_READ)  return invokeRead(params, err);
    if (ns == PAYLOAD_CAP_NS && act == PAYLOAD_CAP_ACTION_RELEASE && !m_payload_bays.empty())
    {
        return actuationInvoke(id, [this, &params, &err]()
                                { return invokeRelease(params, err); }, err);
    }
    if (ns == PAYLOAD_CAP_NS && !m_payload_bays.empty())
    {
        for (const PAYLOAD_RELEASE_CONFIG& bay : m_payload_bays)
        {
            if (act == bay.key)
                return actuationInvoke(id, [this, &bay, &err]()
                                        { return invokeReleaseBay(bay, err); }, err);
        }
    }
    if (ns == GPIO_CAP_NS)
    {
        const PIN_SURFACE* surface = findSurfaceByKey(act);
        if (surface != nullptr
            && (surface->kind == PIN_SURFACE::DIGITAL_OUT || surface->kind == PIN_SURFACE::PWM_OUT))
        {
            return actuationInvoke(id, [this, surface, &params, &err]()
                                    { return invokePin(*surface, params, err); }, err);
        }
        if (m_reserved_pin_keys.count(act))
        {
            err = "pin '" + act + "' is reserved for payload.release";
            return Json_de::object();
        }
    }

    err = "unknown action " + ns + "." + act;
    return Json_de::object();
}


/**
 * @brief "pin" is a configured name (string) or a GPIO number (int).
 */
bool de::gpio::CGPIOMain::resolvePin (const Json_de& pin, GPIO& gpio, std::string& err) const
{
    bool found = false;
    if (pin.is_string())
    {
        found = m_gpio_driver.getGPIOCopyByName(pin.get<std::string>(), gpio);
    }
    else if (pin.is_number_integer() && pin.get<int>() >= 0)
    {
        found = m_gpio_driver.getGPIOCopyByNumber(pin.get<uint>(), gpio);
    }
    if (!found)
    {
        err = "unknown pin " + pin.dump();
        return false;
    }
    if (gpioPinIsReserved(gpio, m_reserved_pins))
    {
        err = "pin '" + gpio.pin_name + "' is reserved for payload.release";
        return false;
    }
    return true;
}


/**
 * @brief legacy GPIO_ACTION PORT_WRITE: a reserved (release) pin refuses
 * the write (D6 - the operator panel can never actuate the release); the
 * driver write goes under m_write_lock like every other write, so it
 * cannot slip between a pulse's generation check and its restore.
 */
bool de::gpio::CGPIOMain::writeLegacy (const uint pin_number, const uint value,
                                       const bool pwm, const uint pwm_width)
{
    GPIO gpio;
    std::string why;
    if (m_gpio_driver.getGPIOCopyByNumber(pin_number, gpio)
        && !CGpioInterlock::legacyWriteAllowed(gpio, m_reserved_pins, why))
    {
        logEventOnce(gpio.pin_name, "GPIO_ACTION", why);
        return false;
    }

    std::lock_guard<std::mutex> lock(m_write_lock);
    if (pwm) m_gpio_driver.writePWM(pin_number, value, pwm_width);
    else     m_gpio_driver.writePin(pin_number, value);
    return true;
}


/**
 * @brief D6: legacy GPIO_ACTION PORT_CONFIG gate. The reservation is by
 * pin name, so the driver's current copy decides; an unknown pin may
 * still not take a reserved name.
 */
bool de::gpio::CGPIOMain::legacyConfigAllowed (const GPIO& candidate,
                                               std::string& why) const
{
    GPIO existing;
    if (m_gpio_driver.getGPIOCopyByNumber(candidate.pin_number, existing))
    {
        return CGpioInterlock::legacyConfigAllowed(existing, candidate.pin_name,
                                                   m_reserved_pins, why);
    }
    if (m_reserved_pins.count(candidate.pin_name) > 0)
    {
        why = "name '" + candidate.pin_name + "' is reserved for payload.release";
        return false;
    }
    return true;
}


Json_de de::gpio::CGPIOMain::invokeWrite (const Json_de& params, std::string& err)
{
    std::lock_guard<std::mutex> lock(m_write_lock);

    GPIO gpio;
    if (!resolvePin(params[GPIO_CAP_PIN], gpio, err)) return Json_de::object();

    const uint value = params[GPIO_CAP_VALUE].get<uint>();
    bool changed = false;

    // same driver calls as GPIO_ACTION PORT_WRITE
    if (gpio.pin_mode == OUTPUT)
    {
        changed = (gpio.pin_value != value);
        m_gpio_driver.writePin(gpio.pin_number, value, CAUSE_INVOKE);
    }
    else if (gpio.pin_mode == PWM_OUTPUT)
    {
        if (!params.contains(GPIO_CAP_PWM))
        {
            err = "pin " + gpio.pin_name + " is PWM: 'pwm' width is required";
            return Json_de::object();
        }
        const uint pwm_width = params[GPIO_CAP_PWM].get<uint>();
        changed = (gpio.pin_pwm_width != pwm_width);
        m_gpio_driver.writePWM(gpio.pin_number, value, pwm_width, CAUSE_INVOKE);
    }
    else
    {
        err = "pin " + std::to_string(gpio.pin_number) + " is not an output";
        return Json_de::object();
    }

    if (changed)
    {
        // refresh the copy with the written state
        m_gpio_driver.getGPIOCopyByNumber(gpio.pin_number, gpio);

        // GCS status as the legacy path does, and the capability state now
        CGPIO_Facade::getInstance().API_sendSingleGPIOStatus("", gpio, false);
        publishPinStateChanges();
    }

    return {{GPIO_CAP_PIN, gpioStateKey(gpio)}, {GPIO_CAP_VALUE, gpioStateValue(gpio)}};
}


Json_de de::gpio::CGPIOMain::invokeRead (const Json_de& params, std::string& err)
{
    GPIO gpio;
    if (!resolvePin(params[GPIO_CAP_PIN], gpio, err)) return Json_de::object();

    if (gpio.pin_mode != INPUT)
    {
        // outputs report the last written value
        return {{GPIO_CAP_VALUE, gpioStateValue(gpio)}};
    }

    return {{GPIO_CAP_VALUE, m_gpio_driver.readPin(gpio.pin_number)}};
}


/**
 * @brief payload.release {bay?}: absent "bay" picks the first bay
 * (the schema default fills it upstream; an unknown name is an error).
 */
Json_de de::gpio::CGPIOMain::invokeRelease (const Json_de& params, std::string& err)
{
    std::string key;
    if (params.contains(PAYLOAD_CAP_BAY))
    {
        if (!params[PAYLOAD_CAP_BAY].is_string())
        {
            err = "payload.release 'bay' must be a string";
            return Json_de::object();
        }
        key = params[PAYLOAD_CAP_BAY].get<std::string>();
    }

    const PAYLOAD_RELEASE_CONFIG* bay = nullptr;
    if (key.empty())
    {
        bay = &m_payload_bays.front();
    }
    else
    {
        for (const PAYLOAD_RELEASE_CONFIG& b : m_payload_bays)
        {
            if (b.key == key) { bay = &b; break; }
        }
        if (bay == nullptr)
        {
            err = "unknown bay '" + key + "'";
            return Json_de::object();
        }
    }
    return invokeReleaseBay(*bay, err);
}


/**
 * @brief release pulse of one bay. Runs on the invoke worker thread (never
 * the receive thread); the result goes out after the pin is back at rest.
 * A successful release fires payload.released {t,bay} and
 * payload.<bay>.released {t,src:"invoke"}.
 */
Json_de de::gpio::CGPIOMain::invokeReleaseBay (const PAYLOAD_RELEASE_CONFIG& bay,
                                               std::string& err)
{
    // D6: the module-side envelope - a release runs only while the
    // unit is armed and flying, and only on an invoke (the legacy
    // panel and pin events never reach this path)
    if (!m_interlock.releaseAllowed(err)) return Json_de::object();

    // per-pin busy: two bays may pulse at once, one pin never twice
    if (!pinBusyAcquire(bay.pin_number))
    {
        err = "release already in progress";
        return Json_de::object();
    }

    payloadRunRelease(bay, [this, &bay](uint v)
    {
        std::lock_guard<std::mutex> lock(m_write_lock);
        if (bay.pwm) m_gpio_driver.writePWM(bay.pin_number, bay.pwm_freq, v, CAUSE_RELEASE);
        else         m_gpio_driver.writePin(bay.pin_number, v, CAUSE_RELEASE);
    });

    pinBusyRelease(bay.pin_number);

    const double t = get_time_usec() / 1000000.0;
    CGPIO_Facade& facade = CGPIO_Facade::getInstance();
    facade.fireEvent(PAYLOAD_CAP_NS, PAYLOAD_CAP_EVENT_RELEASED, {{PAYLOAD_CAP_T, t}, {PAYLOAD_CAP_BAY, bay.key}});
    facade.fireEvent(PAYLOAD_CAP_NS, bay.key + "." + PAYLOAD_CAP_EVENT_RELEASED,
                     {{PAYLOAD_CAP_T, t}, {PAYLOAD_CAP_SRC, "invoke"}});
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "payload.release: pulsed " << bay.name
              << " (bay " << bay.key << ") for " << bay.pulse_ms << " ms"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return {{PAYLOAD_CAP_EVENT_RELEASED, true}, {PAYLOAD_CAP_T, t}, {PAYLOAD_CAP_BAY, bay.key}};
}


/**
 * @brief per-pin action gpio.<key> (GE-04). Digital pins take {on} plus an
 * optional {pulse_ms}; a pulse asserts the on-level and blocks this invoke
 * worker until the restore, like payload.release. PWM pins take {pwm} plus
 * an optional {value} frequency (default = configured).
 */
Json_de de::gpio::CGPIOMain::invokePin (const PIN_SURFACE& surface,
                                       const Json_de& params, std::string& err)
{
    if (surface.kind == PIN_SURFACE::DIGITAL_OUT)
    {
        if (!params.contains(GPIO_CAP_ON) || !params[GPIO_CAP_ON].is_boolean())
        {
            err = "gpio." + surface.key + " needs 'on' (bool)";
            return Json_de::object();
        }
        const bool on = params[GPIO_CAP_ON].get<bool>();

        if (params.contains(GPIO_CAP_PULSE_MS))
        {
            if (!on)
            {
                err = "gpio." + surface.key + ": a pulse asserts the on-level, 'on' must be true";
                return Json_de::object();
            }
            if (!params[GPIO_CAP_PULSE_MS].is_number_integer()
                || params[GPIO_CAP_PULSE_MS].get<int>() < 1
                || params[GPIO_CAP_PULSE_MS].get<int>() > (int) GPIO_PULSE_MS_MAX)
            {
                err = "gpio." + surface.key + ": pulse_ms must be 1.."
                    + std::to_string(GPIO_PULSE_MS_MAX);
                return Json_de::object();
            }
            {
                // stopping check, busy flag and the in-flight count move
                // under one lock so uninit can never pass its wait while
                // a pulse was admitted just as it set m_stopping
                std::lock_guard<std::mutex> lock(m_pulse_lock);
                if (m_stopping.load())
                {
                    err = "module stopping";
                    return Json_de::object();
                }
                if (m_pin_busy[surface.pin_number])
                {
                    err = "pulse already in progress";
                    return Json_de::object();
                }
                m_pin_busy[surface.pin_number] = true;
                ++m_pulses_in_flight;
            }
            // counted like a startPulse worker so uninit waits for this
            // pulse's restore too; blocking like payload.release: the
            // result goes out after the pin is back at its previous level
            const PULSE_IN_FLIGHT in_flight(*this, surface.pin_number);
            runPulse(surface, params[GPIO_CAP_PULSE_MS].get<uint>());
        }
        else
        {
            std::lock_guard<std::mutex> lock(m_write_lock);
            m_gpio_driver.writePin(surface.pin_number, gpioRawFor(surface, on), CAUSE_INVOKE);
        }

        GPIO now;
        m_gpio_driver.getGPIOCopyByNumber(surface.pin_number, now);
        return {{GPIO_CAP_PIN,   surface.key},
                {GPIO_CAP_ON,    gpioLogical(surface, now.pin_value)},
                {GPIO_CAP_VALUE, now.pin_value}};
    }

    // PWM_OUT
    if (!params.contains(GPIO_CAP_PWM) || !params[GPIO_CAP_PWM].is_number_integer())
    {
        err = "gpio." + surface.key + " needs 'pwm' (int 0.." + std::to_string(MAX_PWM) + ")";
        return Json_de::object();
    }
    const uint width = params[GPIO_CAP_PWM].get<uint>();

    GPIO now;
    m_gpio_driver.getGPIOCopyByNumber(surface.pin_number, now);
    int explicit_freq = -1;
    if (params.contains(GPIO_CAP_VALUE) && params[GPIO_CAP_VALUE].is_number_integer()
        && params[GPIO_CAP_VALUE].get<int>() >= 1)
    {
        explicit_freq = params[GPIO_CAP_VALUE].get<int>();
    }
    // explicit param -> live frequency -> configured on_freq; with none
    // the write would only zero the pin, so the action errors instead
    const uint freq = gpioPwmFreq(surface, now.pin_value, explicit_freq);
    if (freq == 0)
    {
        err = "gpio." + surface.key + ": no PWM frequency configured";
        return Json_de::object();
    }

    {
        std::lock_guard<std::mutex> lock(m_write_lock);
        m_gpio_driver.writePWM(surface.pin_number, freq, width, CAUSE_INVOKE);
    }

    m_gpio_driver.getGPIOCopyByNumber(surface.pin_number, now);
    return {{"pin", surface.key}, {GPIO_CAP_VALUE, now.pin_pwm_width}};
}


/**
 * @brief consume a Sync_EventFire envelope whose {d:"gpio.<pin>.<verb>",
 * ed?, n?} is a pin command. Runs on the receive thread and never
 * blocks: pulses go to a worker thread. Anything that does not parse
 * as a command for one of our surfaces is ignored silently; each
 * distinct (key, verb, reason) is logged once.
 */
void de::gpio::CGPIOMain::onEventCommand (const Json_de& andruav_message)
{
    // D6/DE-0188: DRONE_* names feed the release interlock only when a
    // de_mavlink (the configured fcb_module_key) sent them on the intermodule bus; every
    // other name goes on to the pin-command parse
    if (m_interlock.onVehicleEventFire(andruav_message)) return;

    if (!andruav_message.contains(ANDRUAV_PROTOCOL_MESSAGE_CMD)
        || !andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD].is_object()) return;
    const Json_de& cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    if (!cmd.contains("d") || !cmd["d"].is_string()) return;

    std::string key, verb;
    if (!gpioParseEventName(cmd["d"].get<std::string>(), key, verb)) return;

    // nonce dedupe on d|n: drop our own echoes and re-deliveries; the
    // same nonce under a different event name is a different event
    if (cmd.contains("n") && cmd["n"].is_string())
    {
        const std::string dedupe_key =
            gpioDedupeKey(cmd["d"].get<std::string>(), cmd["n"].get<std::string>());
        if (m_emitted_nonces.seen(dedupe_key) || m_inbound_nonces.seen(dedupe_key)) return;
        m_inbound_nonces.add(dedupe_key);
    }

    const PIN_SURFACE* surface = findSurfaceByKey(key);
    if (surface == nullptr)
    {
        logEventOnce(key, verb,
                     m_reserved_pin_keys.count(key)
                         ? "pin reserved for payload.release"
                         : "unknown pin");
        return;
    }
    if (!surface->events)
    {
        logEventOnce(key, verb, "events disabled");
        return;
    }

    const Json_de payload =
        (cmd.contains("ed") && cmd["ed"].is_object()) ? cmd["ed"]
      : (cmd.contains("m")  && cmd["m"].is_object())  ? cmd["m"]
                                                      : Json_de::object();

    // a pulse plans without the write lock (it reads no pin state) and
    // startPulse takes the locks it needs; every other verb reads the
    // pin, plans and writes under m_write_lock so a verb like "toggle"
    // never decides on a stale pin copy
    if (verb == "pulse")
    {
        std::string why;
        const std::optional<WRITE_OP> op =
            gpioPlanCommand(*surface, GPIO(), verb, payload, why);
        if (!op.has_value())
        {
            logEventOnce(key, verb, why);
        }
        else if (!startPulse(*surface, op->pulse_ms))
        {
            logEventOnce(key, verb,
                         m_stopping.load() ? "module stopping" : "pulse already in progress");
        }
        return;
    }

    std::lock_guard<std::mutex> lock(m_write_lock);

    GPIO now;
    if (!m_gpio_driver.getGPIOCopyByNumber(surface->pin_number, now)) return;

    std::string why;
    const std::optional<WRITE_OP> op = gpioPlanCommand(*surface, now, verb, payload, why);
    if (!op.has_value())
    {
        logEventOnce(key, verb, why);
        return;
    }

    switch (op->op)
    {
        case WRITE_OP::WRITE_LEVEL:
            m_gpio_driver.writePin(surface->pin_number, op->value, CAUSE_EVENT);
            break;

        case WRITE_OP::WRITE_PWM:
            m_gpio_driver.writePWM(surface->pin_number, op->value, op->width, CAUSE_EVENT);
            break;

        case WRITE_OP::PULSE:
            break;
    }
}


/**
 * @brief log each distinct ignored event command once.
 */
void de::gpio::CGPIOMain::logEventOnce (const std::string& key, const std::string& verb,
                                        const std::string& reason)
{
    const std::string tag = key + "." + verb + ": " + reason;
    {
        std::lock_guard<std::mutex> lock(m_log_once_lock);
        if (!m_log_once.insert(tag).second) return;
    }
    std::cout << _INFO_CONSOLE_TEXT << "gpio event ignored " << tag << _NORMAL_CONSOLE_TEXT_ << std::endl;
}


bool de::gpio::CGPIOMain::pinBusyAcquire (const uint pin_number)
{
    std::lock_guard<std::mutex> lock(m_pulse_lock);
    if (m_pin_busy[pin_number]) return false;
    m_pin_busy[pin_number] = true;
    return true;
}


void de::gpio::CGPIOMain::pinBusyRelease (const uint pin_number)
{
    std::lock_guard<std::mutex> lock(m_pulse_lock);
    m_pin_busy[pin_number] = false;
}


bool de::gpio::CGPIOMain::startPulse (const PIN_SURFACE& surface, const uint pulse_ms)
{
    {
        // same atomic check+count as the invokePin pulse path: a pulse
        // admitted while uninit sets m_stopping is already counted
        std::lock_guard<std::mutex> lock(m_pulse_lock);
        if (m_stopping.load() || m_pin_busy[surface.pin_number]) return false;
        m_pin_busy[surface.pin_number] = true;
        ++m_pulses_in_flight;
    }
    std::thread([this, surface, pulse_ms]()
    {
        const PULSE_IN_FLIGHT in_flight(*this, surface.pin_number);
        runPulse(surface, pulse_ms);
    }).detach();
    return true;
}


/**
 * @brief assert the on-level, wait pulse_ms, restore the level that was
 * there before - skipped when a non-pulse write happened in between.
 * The caller owns the busy flag and the in-flight count
 * (PULSE_IN_FLIGHT releases both at scope end).
 */
void de::gpio::CGPIOMain::runPulse (const PIN_SURFACE surface, const uint pulse_ms)
{
    uint restore_raw = 0;
    uint64_t generation = 0;
    {
        std::lock_guard<std::mutex> lock(m_write_lock);

        GPIO now;
        const bool before = m_gpio_driver.getGPIOCopyByNumber(surface.pin_number, now)
                            && gpioLogical(surface, now.pin_value);
        restore_raw = gpioRawFor(surface, before);

        m_gpio_driver.writePin(surface.pin_number, gpioRawFor(surface, true), CAUSE_PULSE);

        std::lock_guard<std::mutex> plock(m_pulse_lock);
        generation = m_pin_gen[surface.pin_number];
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(pulse_ms));

    {
        std::lock_guard<std::mutex> lock(m_write_lock);
        std::lock_guard<std::mutex> plock(m_pulse_lock);
        if (gpioPulseShouldRestore(generation, m_pin_gen[surface.pin_number]))
        {
            m_gpio_driver.writePin(surface.pin_number, restore_raw, CAUSE_PULSE);
        }
    }
}


/**
 * @brief poll the configured input pins every scheduler tick: the first
 * sample seeds the driver silently (seedGPIOByNumber, no observer), a
 * debounced edge goes through changeGPIOByNumber (CAUSE_INPUT), so the
 * same table, observer and state publish serve inputs exactly like writes.
 */
void de::gpio::CGPIOMain::pollInputs ()
{
    const uint64_t now_ms = get_time_usec_monotonic() / 1000;

    for (PIN_SURFACE& surface : m_surfaces)
    {
        if (surface.kind != PIN_SURFACE::INPUT_PIN || surface.key.empty()) continue;

        // reads stay outside m_write_lock
        const int raw = m_gpio_driver.readPin(surface.pin_number);
        if (raw < 0) continue;

        switch (gpioDebounce(surface.debounce, raw, now_ms, surface.debounce_ms))
        {
            case DEBOUNCE_BASELINE:
                m_gpio_driver.seedGPIOByNumber(surface.pin_number,
                                               surface.debounce.stable, 0);
                break;

            case DEBOUNCE_EDGE:
                m_gpio_driver.changeGPIOByNumber(surface.pin_number,
                                                 surface.debounce.stable, 0, CAUSE_INPUT);
                break;

            case DEBOUNCE_NONE:
            default:
                break;
        }
    }
}


/**
 * @brief publish the output-pin keys whose value changed since the last
 * publish (the first call sends the full state).
 */
void de::gpio::CGPIOMain::publishPinStateChanges ()
{
    // the snapshot and the diff both run under m_state_lock so two
    // publishers cannot interleave and land the stale one last
    std::lock_guard<std::mutex> lock(m_state_lock);

    Json_de now = Json_de::object();
    for (const GPIO& gpio : m_gpio_driver.getGPIOStatus())
    {
        // the release pins are not gpio resources (TASK-EV-PAY)
        if (gpioPinIsReserved(gpio, m_reserved_pins)) continue;

        if (gpioIsOutput(gpio))
        {
            now[gpioStateKey(gpio)] = gpioStateValue(gpio);
        }
        else if (gpio.pin_mode == INPUT)
        {
            // input keys carry the logical level (debounced, CAUSE_INPUT)
            const PIN_SURFACE* surface = findSurfaceByPin(gpio.pin_number);
            if ((surface != nullptr) && !surface->key.empty())
            {
                now[surface->key] = gpioLogical(*surface, gpio.pin_value) ? 1 : 0;
            }
        }
    }
    if (now.empty()) return;

    const bool full = m_last_state.empty();
    Json_de changed = Json_de::object();
    for (auto it = now.begin(); it != now.end(); ++it)
    {
        if (full || !m_last_state.contains(it.key()) || m_last_state[it.key()] != it.value())
            changed[it.key()] = it.value();
    }
    if (changed.empty()) return;

    m_last_state = now;
    CGPIO_Facade::getInstance().publishState(GPIO_CAP_NS, changed, full);
}

