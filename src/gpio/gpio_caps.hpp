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
#include <string>
#include <thread>
#include <vector>

#include "gpio_driver.hpp"

namespace de
{
namespace gpio
{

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
 * @brief ns "gpio" advert. Wire names match the Phase-2 bridge and the v1
 * importer: write {pin, value, pwm?}, read {pin}. "pin" is a configured pin
 * name (-> n) or a GPIO number (-> p); names are listed in its desc since an
 * enum cannot also accept numbers.
 */
inline Json_de gpioBuildAdvert (const std::vector<GPIO>& pins, const std::string& ver)
{
    std::string names;
    Json_de state = Json_de::object();
    for (const GPIO& gpio : pins)
    {
        if (!gpio.pin_name.empty())
        {
            if (!names.empty()) names += ", ";
            names += gpio.pin_name;
        }
        if (gpioIsOutput(gpio))
        {
            state[gpioStateKey(gpio)] = {{"type", "int"},
                                         {"desc", "GPIO " + std::to_string(gpio.pin_number)
                                            + (gpio.pin_mode == PWM_OUTPUT ? " PWM width" : " level")}};
        }
        else if (gpio.pin_mode == INPUT)
        {
            state[gpioStateKey(gpio)] = {{"type", "int"},
                                         {"desc", "GPIO " + std::to_string(gpio.pin_number)
                                            + " input level"}};
        }
    }

    const std::string pin_desc = names.empty()
        ? "GPIO number"
        : "pin name (" + names + ") or GPIO number";

    const Json_de pin_param = {{"type", {"string", "int"}}, {"desc", pin_desc}};

    Json_de advert =
    {
        {"schema",  "de.cap/1"},
        {"ns",      "gpio"},
        {"module",  "droneengage_rpi_gpio"},
        {"ver",     ver},
        {"desc",    "events: gpio.<pin>.went_on|went_off|changed {v,src}; commands: gpio.<pin>.on|off|toggle|pulse{ms}|set{v}"},
        {"actions", {
            {"write", {
                {"desc", "set an output pin (value) or a PWM pin (value = frequency, pwm = width 0..1024)"},
                {"params", {
                    {"pin",   pin_param},
                    {"value", {{"type", "int"}, {"min", 0}}},
                    {"pwm",   {{"type", "int"}, {"optional", true}, {"min", 0}, {"max", MAX_PWM}, {"desc", "PWM width, PWM pins only"}}}
                }}
            }},
            {"read", {
                {"desc", "read an input pin"},
                {"params", {
                    {"pin", pin_param}
                }}
            }}
        }}
    };
    if (!state.empty()) advert["state"] = state;
    return advert;
}


/**
 * @brief "payload_release" config block:
 *   digital: { "name": "drop_relay", "release_value": 1, "rest_value": 0, "pulse_ms": 1500 }
 *   PWM:     { "name": "drop_servo", "release_width": 102, "rest_width": 51, "pulse_ms": 1500 }
 * PWM widths use the driver's duty scale 0..MAX_PWM (1024), not
 * microseconds: at 50 Hz a 1 ms servo pulse is ~51 and 2 ms is ~102.
 */
typedef struct PAYLOAD_RELEASE_CONFIG
{
    bool enabled = false;
    std::string name;
    uint pin_number = 0;
    bool pwm = false;
    uint release = 0;       // value (digital) or width (PWM)
    uint rest = 0;
    uint pwm_freq = 0;      // PWM pins: the pin's configured frequency
    uint pulse_ms = 1500;
} PAYLOAD_RELEASE_CONFIG;


/**
 * @brief parse the optional "payload_release" block against the configured
 * pins. Absent block -> enabled=false and true. Returns false (err set) when
 * the block is present but unusable; the payload advert is then skipped.
 */
inline bool payloadParseConfig (const Json_de& config, const std::vector<GPIO>& pins,
                                PAYLOAD_RELEASE_CONFIG& out, std::string& err)
{
    out = PAYLOAD_RELEASE_CONFIG();
    if (!config.contains("payload_release")) return true;

    const Json_de& blk = config["payload_release"];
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

    out.enabled = true;
    return true;
}


/**
 * @brief ns "payload" advert (same shape as de_mavlink's fc_gripper provider).
 */
inline Json_de payloadBuildAdvert (const PAYLOAD_RELEASE_CONFIG& cfg, const std::string& ver)
{
    return
    {
        {"schema",  "de.cap/1"},
        {"ns",      "payload"},
        {"module",  "droneengage_rpi_gpio"},
        {"ver",     ver},
        {"actions", {
            {"release", {
                {"desc", "pulse the release pin '" + cfg.name + "' for "
                            + std::to_string(cfg.pulse_ms) + " ms"},
                {"timeout_s", 5}
            }}
        }},
        {"events", {
            {"released", {
                {"desc", "payload released"},
                {"payload", {{"t", {{"type", "number"}, {"desc", "unix time, seconds"}}}}}
            }}
        }},
        {"state", {
            {"armed_pin", {{"type", "string"}, {"desc", "release pin name"}}}
        }}
    };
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
