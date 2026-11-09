#ifndef GPIO_CAPS_H_
#define GPIO_CAPS_H_

/**
 * @file gpio_caps.hpp
 * @brief Phase-3 (TASK-P3-05) capability logic for de_rpi_gpio, kept free of
 * WiringPi and the DE bus so it can be tested standalone:
 * - the "gpio" advert built from the configured pins,
 * - the optional "payload_release" config block and its "payload" advert,
 * - the release pulse sequence against an injected pin writer.
 */

#include <chrono>
#include <functional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "gpio_driver.hpp"
#include "../de_common/de_databus/cap_schema.hpp"

namespace de
{
namespace gpio
{
// capability wire names (de.cap/1) shared by the adverts, the invoke
// handlers and the fire paths of both namespaces - a free-text typo
// would compile and break the contract silently.
constexpr const char* GPIO_CAP_NS             = "gpio";
constexpr const char* GPIO_CAP_ACTION_WRITE   = "write";
constexpr const char* GPIO_CAP_ACTION_READ    = "read";
constexpr const char* GPIO_CAP_PIN            = "pin";
constexpr const char* GPIO_CAP_VALUE          = "value";
constexpr const char* GPIO_CAP_PWM            = "pwm";
constexpr const char* GPIO_CAP_ON             = "on";
constexpr const char* GPIO_CAP_PULSE_MS       = "pulse_ms";
constexpr const char* GPIO_CAP_VERB_WENT_ON   = "went_on";
constexpr const char* GPIO_CAP_VERB_WENT_OFF  = "went_off";
constexpr const char* GPIO_CAP_VERB_CHANGED   = "changed";
constexpr const char* GPIO_CAP_VERB_ON        = "on";
constexpr const char* GPIO_CAP_VERB_OFF       = "off";
constexpr const char* GPIO_CAP_VERB_TOGGLE    = "toggle";
constexpr const char* GPIO_CAP_VERB_PULSE     = "pulse";
constexpr const char* GPIO_CAP_VERB_SET       = "set";
constexpr const char* GPIO_CAP_V              = "v";
constexpr const char* GPIO_CAP_SRC            = "src";
constexpr const char* GPIO_CAP_MS             = "ms";
constexpr const char* GPIO_CAP_RES_OUT        = "out";
constexpr const char* GPIO_CAP_RES_PWM        = "pwm";
constexpr const char* GPIO_CAP_RES_IN         = "in";
constexpr const char* GPIO_CAP_RES_OTHER      = "other";

constexpr const char* PAYLOAD_CAP_NS             = "payload";
constexpr const char* PAYLOAD_CAP_ACTION_RELEASE = "release";
constexpr const char* PAYLOAD_CAP_EVENT_RELEASED = "released";
constexpr const char* PAYLOAD_CAP_BAY            = "bay";
constexpr const char* PAYLOAD_CAP_T              = "t";
constexpr const char* PAYLOAD_CAP_SRC            = "src";
constexpr const char* PAYLOAD_CAP_ARMED_PIN      = "armed_pin";


/**
 * @brief state key for a pin: its name when it is a valid capability name,
 * "gpio_<n>" otherwise.
 */
inline std::string gpioStateKey (const GPIO& gpio)
{
    const std::string& n = gpio.pin_name;
    bool valid = !n.empty() && n.size() <= 32 && (n[0] >= 'a' && n[0] <= 'z');
    for (const char c : n)
    {
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_'))
        {
            valid = false;
            break;
        }
    }
    return valid ? n : "gpio_" + std::to_string(gpio.pin_number);
}

/**
 * @brief state value for an output pin: the level for OUTPUT, the duty width
 * for PWM_OUTPUT (pin_value holds the PWM frequency there).
 */
inline int gpioStateValue (const GPIO& gpio)
{
    return (gpio.pin_mode == PWM_OUTPUT) ? (int) gpio.pin_pwm_width : (int) gpio.pin_value;
}

inline bool gpioIsOutput (const GPIO& gpio)
{
    return gpio.pin_mode == OUTPUT || gpio.pin_mode == PWM_OUTPUT;
}


/**
 * @brief one "payload_release" bay (TASK-EV-PAY Part B). The config block
 * is either one object (one bay, optional "key" default "main"):
 *   digital: { "name": "drop_relay", "release_value": 1, "rest_value": 0, "pulse_ms": 1500 }
 *   PWM:     { "name": "drop_servo", "release_width": 102, "rest_width": 51, "pulse_ms": 1500 }
 * or an array of such objects, each carrying a "key":
 *   [ { "key": "left",  "name": "drop_l", ... },
 *     { "key": "right", "name": "drop_r", ... } ]
 * PWM widths use the driver's duty scale 0..MAX_PWM (1024), not
 * microseconds: at 50 Hz a 1 ms servo pulse is ~51 and 2 ms is ~102.
 */
typedef struct PAYLOAD_RELEASE_CONFIG
{
    std::string key = "main";  // payload.<key> action / .released fact
    std::string name;
    uint pin_number = 0;
    bool pwm = false;
    uint release = 0;       // value (digital) or width (PWM)
    uint rest = 0;
    uint pwm_freq = 0;      // PWM pins: the pin's configured frequency
    uint pulse_ms = 1500;
} PAYLOAD_RELEASE_CONFIG;


/**
 * @brief a bay "key" is a capability name and never "release" - the frozen
 * action owns that name.
 */
inline bool payloadValidBayKey (const std::string& key)
{
    return de::comm::capIsValidName(key) && key != "release";
}


/**
 * @brief parse one payload_release object (the pin + pulse fields) into
 * `out`; the bay key is handled by the caller. Returns false with err set
 * when the pin is unusable.
 */
inline bool payloadParseBay (const Json_de& blk, const std::vector<GPIO>& pins,
                             PAYLOAD_RELEASE_CONFIG& out, std::string& err)
{
    out = PAYLOAD_RELEASE_CONFIG();
    if (!blk.is_object() || !blk.contains("name") || !blk["name"].is_string())
    {
        err = "payload_release needs a 'name' of a configured pin";
        return false;
    }
    out.name = blk["name"].get<std::string>();

    const GPIO* pin = nullptr;
    for (const GPIO& gpio : pins)
    {
        if (gpio.pin_name == out.name) { pin = &gpio; break; }
    }
    if (pin == nullptr)
    {
        err = "payload_release pin '" + out.name + "' is not in pins[]";
        return false;
    }
    out.pin_number = pin->pin_number;

    auto uintField = [&blk](const char* key, uint& v) -> bool
    {
        if (!blk.contains(key)) return false;
        if (!blk[key].is_number_integer() || blk[key].get<int>() < 0) return false;
        v = blk[key].get<uint>();
        return true;
    };

    if (pin->pin_mode == PWM_OUTPUT)
    {
        out.pwm = true;
        out.pwm_freq = pin->pin_value;
        if (!uintField("release_width", out.release) || !uintField("rest_width", out.rest))
        {
            err = "payload_release on PWM pin '" + out.name + "' needs release_width and rest_width";
            return false;
        }
        if (out.release > MAX_PWM || out.rest > MAX_PWM)
        {
            // writePWM clamps above MAX_PWM - a microsecond value would
            // silently become 100% duty
            err = "payload_release widths are duty 0.." + std::to_string(MAX_PWM)
                + " (50 Hz: 1 ms ~ 51, 2 ms ~ 102), not microseconds";
            return false;
        }
    }
    else if (pin->pin_mode == OUTPUT)
    {
        if (!uintField("release_value", out.release) || !uintField("rest_value", out.rest))
        {
            err = "payload_release on pin '" + out.name + "' needs release_value and rest_value";
            return false;
        }
    }
    else
    {
        err = "payload_release pin '" + out.name + "' is not an output pin";
        return false;
    }

    if (blk.contains("pulse_ms"))
    {
        uint pulse = 0;
        if (!uintField("pulse_ms", pulse) || pulse == 0 || pulse > 4000)
        {
            // must finish well inside the action's timeout_s (5 s)
            err = "payload_release pulse_ms must be 1..4000";
            return false;
        }
        out.pulse_ms = pulse;
    }

    return true;
}


/**
 * @brief parse the optional "payload_release" block against the configured
 * pins into the bay list. Absent block -> empty list and true (the
 * provider stays off). Key problems (missing/invalid/reserved/duplicate)
 * skip the bay with a warning; pin or field problems return false with
 * err set - the payload advert is then skipped entirely.
 */
inline bool payloadParseConfig (const Json_de& config, const std::vector<GPIO>& pins,
                                std::vector<PAYLOAD_RELEASE_CONFIG>& bays,
                                std::vector<std::string>& warnings, std::string& err)
{
    bays.clear();
    if (!config.contains("payload_release")) return true;

    const Json_de& blk = config["payload_release"];

    auto keyUsable = [&bays, &warnings](const Json_de& entry,
                                        const std::string& label,
                                        std::string& key) -> bool
    {
        if (!entry.contains("key") || !entry["key"].is_string())
        {
            warnings.push_back(label + " needs a string 'key'; skipped");
            return false;
        }
        key = entry["key"].get<std::string>();
        if (!payloadValidBayKey(key))
        {
            warnings.push_back(label + " key '" + key
                + "' is not a usable bay name; skipped");
            return false;
        }
        for (const PAYLOAD_RELEASE_CONFIG& bay : bays)
        {
            if (bay.key == key)
            {
                warnings.push_back(label + " key '" + key
                    + "' collides with an earlier bay; skipped");
                return false;
            }
        }
        return true;
    };

    if (blk.is_object())
    {
        // single bay; the optional key defaults to "main"
        std::string key = "main";
        if (blk.contains("key"))
        {
            if (!blk["key"].is_string())
            {
                warnings.push_back("payload_release 'key' must be a string; "
                    "payload provider off");
                return true;
            }
            key = blk["key"].get<std::string>();
        }
        if (!payloadValidBayKey(key))
        {
            warnings.push_back("payload_release key '" + key
                + "' is not a usable bay name; payload provider off");
            return true;
        }
        PAYLOAD_RELEASE_CONFIG bay;
        if (!payloadParseBay(blk, pins, bay, err)) return false;
        bay.key = key;
        bays.push_back(bay);
        return true;
    }

    if (!blk.is_array())
    {
        err = "payload_release must be an object or an array of bay objects";
        return false;
    }

    for (size_t i = 0; i < blk.size(); ++i)
    {
        const Json_de& entry = blk[i];
        const std::string label =
            "payload_release[" + std::to_string(i) + "]";
        if (!entry.is_object())
        {
            warnings.push_back(label + " is not an object; skipped");
            continue;
        }
        std::string key;
        if (!keyUsable(entry, label, key)) continue;
        PAYLOAD_RELEASE_CONFIG bay;
        if (!payloadParseBay(entry, pins, bay, err)) return false;
        bay.key = key;
        bays.push_back(bay);
    }
    if (bays.empty())
    {
        warnings.push_back("payload_release produced no usable bay; "
            "payload provider off");
    }
    return true;
}


/**
 * @brief TASK-EV-PAY: a pin named by a payload_release bay is not a gpio
 * resource - it gets no event surface, no per-pin action and gpio
 * write/read reject it. Only payload.release / payload.<bay> (and the
 * legacy, permission-checked GPIO_ACTION path) drive it.
 */
inline bool gpioPinIsReserved (const GPIO& gpio, const std::set<std::string>& reserved_pins)
{
    return reserved_pins.count(gpio.pin_name) > 0;
}


/**
 * @brief ns "payload" advert (same shape as de_mavlink's fc_gripper
 * provider). The frozen names stay byte-identical (release, released {t},
 * armed_pin); EV-PAY adds one payload.<key> action per bay, the optional
 * "bay" param on release and the optional "bay" field on released. The
 * payload namespace has no command events.
 */
inline Json_de payloadBuildAdvert (const std::vector<PAYLOAD_RELEASE_CONFIG>& bays,
                                   const std::string& ver)
{
    de::comm::CCapAdvert advert;
    advert.reset(PAYLOAD_CAP_NS, "droneengage_rpi_gpio", ver);
    advert.desc("facts: payload.released {t,bay?} and "
                "payload.<bay>.released {t,src} once per release; "
                "the payload namespace has no command events");

    de::comm::CCapAction release;
    if (!bays.empty())
    {
        Json_de keys = Json_de::array();
        for (const PAYLOAD_RELEASE_CONFIG& bay : bays) keys.push_back(bay.key);
        const std::string desc = bays.size() == 1
            ? "pulse the release pin '" + bays.front().name + "' for "
                + std::to_string(bays.front().pulse_ms) + " ms"
            : "pulse a release pin for its pulse_ms ('bay' picks which)";
        const std::string bay_desc =
            "bay to release; default '" + bays.front().key + "'";
        release.desc(desc.c_str()).timeout_s(5)
            .param(PAYLOAD_CAP_BAY, de::comm::CCapParam(de::comm::CAP_TYPE_ENUM)
                .values(keys).optional().defaultValue(bays.front().key)
                .desc(bay_desc.c_str()));
        for (const PAYLOAD_RELEASE_CONFIG& bay : bays)
        {
            const std::string d =
                "release bay '" + bay.key + "': pulse pin '"
                + bay.name + "' for " + std::to_string(bay.pulse_ms) + " ms";
            advert.action(bay.key.c_str(), de::comm::CCapAction()
                .desc(d.c_str()).timeout_s(5));
        }
    }
    else
    {
        release.desc("pulse the release pin").timeout_s(5);
    }
    advert.action(PAYLOAD_CAP_ACTION_RELEASE, release);

    advert.event(PAYLOAD_CAP_EVENT_RELEASED, de::comm::CCapEvent()
        .desc("payload released")
        .param(PAYLOAD_CAP_T,   de::comm::CCapParam(de::comm::CAP_TYPE_NUMBER)
            .desc("unix time, seconds"))
        .param(PAYLOAD_CAP_BAY, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
            .optional().desc("released bay key")));

    advert.state(PAYLOAD_CAP_ARMED_PIN, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
        .desc("first bay's release pin name"));

    return advert.getJSON();
}


/**
 * @brief the release pulse: release level/width, wait pulse_ms, rest
 * level/width. write(level_or_width) drives the pin; sleep is injectable
 * for tests. Blocks for pulse_ms - call it from a worker thread.
 */
inline void payloadRunRelease (const PAYLOAD_RELEASE_CONFIG& cfg,
                               const std::function<void(uint)>& write,
                               const std::function<void(uint)>& sleep_ms =
                                   [](uint ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); })
{
    write(cfg.release);
    sleep_ms(cfg.pulse_ms);
    write(cfg.rest);
}

}
}

#endif
