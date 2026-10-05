#include <iostream>
#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../defines.hpp"

#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_databus/localConfigFile.hpp"
#include "gpio_main.hpp"
#include "gpio_facade.hpp"
#include "gpio_driver.hpp"


void de::gpio::CGPIOMain::loopScheduler()
{
    
    while (!m_exit_thread)
    {
        try
        {
            // timer each 10m sec.
            wait_time_nsec (0,10000000);

            m_counter++;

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


    m_scheduler_thread = std::thread{[&](){ loopScheduler(); }};

    
    return true;
}

bool de::gpio::CGPIOMain::uninit()
{
    m_exit_thread = true;

    // Wait for the thread to finish
    m_scheduler_thread.join();
    
    return true;
}


// ---------------------------------------------------------------------------
// Phase-3 capabilities (TASK-P3-05).
// gpio.write/read run the same driver calls as GPIO_ACTION PORT_WRITE/READ;
// payload.release pulses the pin named in the "payload_release" config block.
// Legacy GPIO_ACTION handling in gpio_parser.cpp is unchanged.
// ---------------------------------------------------------------------------

void de::gpio::CGPIOMain::setupCapabilities (const std::string& ver)
{
    const std::vector<GPIO> pins = m_gpio_driver.getGPIOStatus();
    const Json_de& jsonConfig = de::CConfigFile::getInstance().GetConfigJSON();

    std::vector<std::string> surface_warnings;
    m_surfaces = gpioBuildSurfaces(jsonConfig.value("pins", Json_de::array()), pins,
                                 surface_warnings);
    for (const std::string& warning : surface_warnings)
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "gpio surface: " << warning << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    std::vector<std::string> adverts;
    adverts.push_back(gpioBuildAdvert(pins, ver).dump());

    std::string err;
    if (!payloadParseConfig(jsonConfig, pins, m_payload, err))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "payload_release ignored: " << err << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    if (m_payload.enabled)
    {
        adverts.push_back(payloadBuildAdvert(m_payload, ver).dump());
    }

    CGPIO_Facade& facade = CGPIO_Facade::getInstance();
    if (!facade.setCapabilities(adverts))
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "capability advert rejected for ns gpio" << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return;
    }

    facade.onInvoke([this](const std::string& id, const std::string& ns,
                           const std::string& act, const Json_de& params,
                           std::string& err) -> Json_de
    {
        return onCapabilityInvoke(id, ns, act, params, err);
    });

    m_caps_advertised = true;

    // attach the pin-change observer last: boot and capability setup stay
    // silent, every later change emits gpio.<pin>.went_on|went_off|changed
    m_gpio_driver.setChangeObserver([this](const PIN_CHANGE& change)
    {
        onPinChange(change);
    });

    if (m_payload.enabled)
    {
        facade.publishState("payload", {{"armed_pin", m_payload.name}}, true);
    }
}


/**
 * @brief driver observer: edge notifications for surfaced pins, then the
 * state publish. Runs outside the driver lock on the writer's thread.
 */
void de::gpio::CGPIOMain::onPinChange (const PIN_CHANGE& change)
{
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
        CGPIO_Facade::getInstance().fireEvent("gpio", key_verb, payload);
    m_emitted_nonces.add(nonce);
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


Json_de de::gpio::CGPIOMain::onCapabilityInvoke (const std::string& id, const std::string& ns,
                                                 const std::string& act, const Json_de& params,
                                                 std::string& err)
{
    (void) id;

    if (ns == "gpio" && act == "write") return invokeWrite(params, err);
    if (ns == "gpio" && act == "read")  return invokeRead(params, err);
    if (ns == "payload" && act == "release" && m_payload.enabled) return invokeRelease(err);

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
    if (!found) err = "unknown pin " + pin.dump();
    return found;
}


Json_de de::gpio::CGPIOMain::invokeWrite (const Json_de& params, std::string& err)
{
    std::lock_guard<std::mutex> lock(m_write_lock);

    GPIO gpio;
    if (!resolvePin(params["pin"], gpio, err)) return Json_de::object();

    const uint value = params["value"].get<uint>();
    bool changed = false;

    // same driver calls as GPIO_ACTION PORT_WRITE
    if (gpio.pin_mode == OUTPUT)
    {
        changed = (gpio.pin_value != value);
        m_gpio_driver.writePin(gpio.pin_number, value, CAUSE_INVOKE);
    }
    else if (gpio.pin_mode == PWM_OUTPUT)
    {
        if (!params.contains("pwm"))
        {
            err = "pin " + gpio.pin_name + " is PWM: 'pwm' width is required";
            return Json_de::object();
        }
        const uint pwm_width = params["pwm"].get<uint>();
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

    return {{"pin", gpioStateKey(gpio)}, {"value", gpioStateValue(gpio)}};
}


Json_de de::gpio::CGPIOMain::invokeRead (const Json_de& params, std::string& err)
{
    GPIO gpio;
    if (!resolvePin(params["pin"], gpio, err)) return Json_de::object();

    if (gpio.pin_mode != INPUT)
    {
        // outputs report the last written value
        return {{"value", gpioStateValue(gpio)}};
    }

    return {{"value", m_gpio_driver.readPin(gpio.pin_number)}};
}


/**
 * @brief release pulse. Runs on the invoke worker thread (never the receive
 * thread); the result goes out after the pin is back at rest.
 */
Json_de de::gpio::CGPIOMain::invokeRelease (std::string& err)
{
    bool expected = false;
    if (!m_releasing.compare_exchange_strong(expected, true))
    {
        err = "release already in progress";
        return Json_de::object();
    }

    const PAYLOAD_RELEASE_CONFIG cfg = m_payload;
    payloadRunRelease(cfg, [this, &cfg](uint v)
    {
        std::lock_guard<std::mutex> lock(m_write_lock);
        if (cfg.pwm) m_gpio_driver.writePWM(cfg.pin_number, cfg.pwm_freq, v, CAUSE_RELEASE);
        else         m_gpio_driver.writePin(cfg.pin_number, v, CAUSE_RELEASE);
    });

    m_releasing = false;

    const double t = get_time_usec() / 1000000.0;
    CGPIO_Facade::getInstance().fireEvent("payload", "released", {{"t", t}});
    std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "payload.release: pulsed " << cfg.name
              << " for " << cfg.pulse_ms << " ms" << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return {{"released", true}, {"t", t}};
}


/**
 * @brief publish the output-pin keys whose value changed since the last
 * publish (the first call sends the full state).
 */
void de::gpio::CGPIOMain::publishPinStateChanges ()
{
    Json_de now = Json_de::object();
    for (const GPIO& gpio : m_gpio_driver.getGPIOStatus())
    {
        if (gpioIsOutput(gpio)) now[gpioStateKey(gpio)] = gpioStateValue(gpio);
    }
    if (now.empty()) return;

    std::lock_guard<std::mutex> lock(m_state_lock);
    const bool full = m_last_state.empty();
    Json_de changed = Json_de::object();
    for (auto it = now.begin(); it != now.end(); ++it)
    {
        if (full || !m_last_state.contains(it.key()) || m_last_state[it.key()] != it.value())
            changed[it.key()] = it.value();
    }
    if (changed.empty()) return;

    m_last_state = now;
    CGPIO_Facade::getInstance().publishState("gpio", changed, full);
}

