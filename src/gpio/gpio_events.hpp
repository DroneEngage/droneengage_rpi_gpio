#ifndef GPIO_EVENTS_H_
#define GPIO_EVENTS_H_

/**
 * @file gpio_events.hpp
 * @brief GPIO-Events megaplan (GE-01..GE-05): the pure half of the
 * gpio.<pin>.<verb> event & command surface - pin surface model, event
 * name parsing, edge detection, command planning, nonce dedupe and input
 * debounce. No WiringPi, no bus; covered by src/gpio/test.
 */

#include <climits>
#include <deque>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "gpio_caps.hpp"
#include "gpio_driver.hpp"
#include "../de_common/de_databus/cap_schema.hpp"

namespace de
{
namespace gpio
{

#define GPIO_PULSE_MS_DEFAULT   500
#define GPIO_PULSE_MS_MAX       4000
#define GPIO_DEBOUNCE_MS_DEFAULT 50
#define GPIO_DEBOUNCE_MS_MAX    10000

/**
 * @brief input debounce state (one per INPUT_PIN surface). A new level
 * must hold for debounce_ms before it becomes the stable level; the
 * first sample establishes the baseline without an edge.
 */
typedef struct DEBOUNCE
{
    int stable = -1;
    int candidate = -1;
    uint64_t since_ms = 0;
} DEBOUNCE;


/**
 * @brief what one debounced input sample produced (GF-03): NONE is no
 * change, BASELINE is the first sample that seeded the stable level
 * (stored silently, not an edge), EDGE is a debounced stable change.
 */
typedef enum {
    DEBOUNCE_NONE     = 0,
    DEBOUNCE_BASELINE = 1,
    DEBOUNCE_EDGE     = 2
} ENUM_DEBOUNCE_RESULT;


/**
 * @brief one pin's event/command surface, built once from the config
 * "pins" block plus the driver's pin table (config-time pins only).
 * key == "" marks a pin whose state key collided with an earlier one:
 * it keeps working through legacy paths but has no event surface.
 */
typedef struct PIN_SURFACE
{
    uint pin_number;
    std::string key;        // gpioStateKey(); unique, or "" when it collided
                            // or is reserved for payload.release (skipped)
    bool events;            // config "events"; default !SYSTEM
    bool active_low;        // digital only
    uint on_width;          // PWM: config "width"; 0 = PWM `on` rejected
    uint on_freq;           // PWM: config "value" = frequency; 0 = none configured (GF-05)
    uint pulse_ms;          // default 500, 1..4000
    uint debounce_ms;       // inputs: default 50, 0..10000
    enum Kind { DIGITAL_OUT, PWM_OUT, INPUT_PIN, OTHER } kind;
    DEBOUNCE debounce;      // inputs: the debounced level (GE-05)
} PIN_SURFACE;


/**
 * @brief read a bool option from a pins[] entry. Returns false (out
 * untouched) when the key is absent; true otherwise - `ok` reports
 * whether the value was usable.
 */
inline bool gpioCfgBool (const Json_de& entry, const char* name, bool& out, bool& ok)
{
    if (!entry.contains(name)) return false;
    ok = entry[name].is_boolean();
    if (ok) out = entry[name].get<bool>();
    return true;
}


/**
 * @brief read an int option from a pins[] entry, clamped to a range.
 * Same contract as gpioCfgBool.
 */
inline bool gpioCfgUint (const Json_de& entry, const char* name,
                         const uint lo, const uint hi, uint& out, bool& ok)
{
    if (!entry.contains(name)) return false;
    ok = entry[name].is_number_integer();
    if (ok)
    {
        const long long v = entry[name].get<long long>();
        ok = (v >= (long long) lo) && (v <= (long long) hi);
        if (ok) out = (uint) v;
    }
    return true;
}


/**
 * @brief build the pin surfaces, in config order. A key collision (two
 * pins mapping to the same state key) keeps the first pin's surface and
 * gives the later one key="" plus a warning. A bad option type or range
 * falls back to the default with a warning; the pin is never dropped.
 * reserved_pins (the payload_release bay pin names, empty when none)
 * strips the surface key and forces events off - an explicit events:true
 * on one is overridden with a warning (TASK-EV-PAY).
 */
inline std::vector<PIN_SURFACE> gpioBuildSurfaces (const Json_de& pins_cfg,
                                                 const std::vector<GPIO>& pins,
                                                 const std::set<std::string>& reserved_pins,
                                                 std::vector<std::string>& warnings)
{
    std::vector<PIN_SURFACE> surfaces;
    std::set<std::string> used_keys;
    if (!pins_cfg.is_array()) return surfaces;

    for (const Json_de& entry : pins_cfg)
    {
        if (!entry.is_object()
            || !entry.contains("gpio") || !entry["gpio"].is_number_integer())
            continue;

        const uint pin_number = entry["gpio"].get<uint>();

        const GPIO* gpio = nullptr;
        for (const GPIO& g : pins)
        {
            if (g.pin_number == pin_number) { gpio = &g; break; }
        }
        if (gpio == nullptr) continue;

        const std::string label = gpio->pin_name.empty()
            ? "GPIO " + std::to_string(pin_number)
            : "pin '" + gpio->pin_name + "'";
        const bool reserved = gpioPinIsReserved(*gpio, reserved_pins);

        PIN_SURFACE surface;
        surface.pin_number = pin_number;
        surface.kind = (gpio->pin_mode == OUTPUT)    ? PIN_SURFACE::DIGITAL_OUT
                     : (gpio->pin_mode == PWM_OUTPUT) ? PIN_SURFACE::PWM_OUT
                     : (gpio->pin_mode == INPUT)      ? PIN_SURFACE::INPUT_PIN
                                                     : PIN_SURFACE::OTHER;
        surface.events     = (gpio->gpio_type != SYSTEM) && !reserved;
        surface.active_low = false;
        surface.on_width   = 0;
        surface.on_freq    = 0;
        surface.pulse_ms   = GPIO_PULSE_MS_DEFAULT;
        surface.debounce_ms = GPIO_DEBOUNCE_MS_DEFAULT;

        surface.key = gpioStateKey(*gpio);
        if (!used_keys.insert(surface.key).second)
        {
            warnings.push_back(label + " key '" + surface.key
                + "' collides with an earlier pin; its event surface is skipped");
            surface.key = "";
        }

        bool ok = true, present = false;
        bool events = surface.events;
        present = gpioCfgBool(entry, "events", events, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'events'; using default "
                + std::string(surface.events ? "true" : "false"));
        }
        else if (present)
        {
            surface.events = events;
        }

        // TASK-EV-PAY: the release pin keeps its surface row but loses
        // the key - no gpio.<pin> commands, no went_* facts, no action
        if (reserved)
        {
            if (present && ok && events)
            {
                warnings.push_back(label + " events:true overridden; "
                    "reserved for payload.release");
            }
            surface.events = false;
            surface.key = "";
        }

        bool active_low = false;
        present = gpioCfgBool(entry, "active_low", active_low, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'active_low'; using false");
        }
        else if (present)
        {
            surface.active_low = active_low;
        }

        uint width = 0;
        present = gpioCfgUint(entry, "width", 0, MAX_PWM, width, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'width'; using 0");
        }
        else if (present)
        {
            surface.on_width = width;
        }

        // on a PWM pin config "value" is the frequency; it is the
        // remembered on_freq a command falls back to after a legacy off
        // zeroed the live one (GF-05)
        if (surface.kind == PIN_SURFACE::PWM_OUT)
        {
            uint on_freq = 0;
            present = gpioCfgUint(entry, "value", 0, UINT_MAX, on_freq, ok);
            if (present && !ok)
            {
                warnings.push_back(label + " bad 'value'; using 0");
            }
            else if (present)
            {
                surface.on_freq = on_freq;
            }
        }

        uint pulse_ms = surface.pulse_ms;
        present = gpioCfgUint(entry, "pulse_ms", 1, GPIO_PULSE_MS_MAX, pulse_ms, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'pulse_ms'; using "
                + std::to_string(surface.pulse_ms));
        }
        else if (present)
        {
            surface.pulse_ms = pulse_ms;
        }

        uint debounce_ms = surface.debounce_ms;
        present = gpioCfgUint(entry, "debounce_ms", 0, GPIO_DEBOUNCE_MS_MAX, debounce_ms, ok);
        if (present && !ok)
        {
            warnings.push_back(label + " bad 'debounce_ms'; using "
                + std::to_string(surface.debounce_ms));
        }
        else if (present)
        {
            surface.debounce_ms = debounce_ms;
        }

        surfaces.push_back(surface);
    }

    return surfaces;
}


/**
 * @brief logical level of a pin read/write. Digital and input pins map
 * the raw level through active_low; for PWM pass the duty width as raw.
 */
inline bool gpioLogical (const PIN_SURFACE& surface, const uint raw)
{
    if (surface.kind == PIN_SURFACE::PWM_OUT) return raw > 0;
    return (raw != 0) != surface.active_low;
}


/**
 * @brief raw write value for a digital pin's logical level
 * (active_low aware).
 */
inline uint gpioRawFor (const PIN_SURFACE& surface, const bool on)
{
    return (on != surface.active_low) ? 1 : 0;
}


/**
 * @brief parse "gpio.<key>.<verb>" into key and verb; both segments must
 * be valid capability names. Anything else returns false.
 */
inline bool gpioParseEventName (const std::string& d, std::string& key, std::string& verb)
{
    static const std::string prefix = std::string(GPIO_CAP_NS) + ".";
    if (d.compare(0, prefix.size(), prefix) != 0) return false;

    const std::string rest = d.substr(prefix.size());
    const size_t dot = rest.find('.');
    if (dot == std::string::npos || dot == 0 || dot == rest.size() - 1)
        return false;

    const std::string k = rest.substr(0, dot);
    const std::string v = rest.substr(dot + 1);
    if (!de::comm::capIsValidName(k) || !de::comm::capIsValidName(v))
        return false;

    key = k;
    verb = v;
    return true;
}


/**
 * @brief PIN_CHANGE cause -> the "src" string carried in notifications.
 */
inline const char* gpioCauseName (const ENUM_GPIO_CAUSE cause)
{
    switch (cause)
    {
        case CAUSE_INVOKE:  return "invoke";
        case CAUSE_EVENT:   return "event";
        case CAUSE_PULSE:   return "pulse";
        case CAUSE_INPUT:   return "input";
        case CAUSE_RELEASE: return "release";
        case CAUSE_LEGACY:
        default:            return "legacy";
    }
}


/**
 * @brief edge-only notification rules. Given a surface and a driver
 * PIN_CHANGE, returns the (verb, payload) pairs to fire - empty when the
 * change is not an edge. "v" = logical level for digital and input pins,
 * width for PWM; "src" = the cause name.
 */
inline std::vector<std::pair<std::string, Json_de>> gpioEdgeEvents (
    const PIN_SURFACE& surface, const PIN_CHANGE& change)
{
    std::vector<std::pair<std::string, Json_de>> out;

    const bool is_pwm = (surface.kind == PIN_SURFACE::PWM_OUT);
    const uint old_level = is_pwm ? change.old_width : change.old_value;
    const uint new_level = is_pwm ? change.new_width : change.new_value;

    const bool was = gpioLogical(surface, old_level);
    const bool now = gpioLogical(surface, new_level);

    if (was != now)
    {
        Json_de payload =
        {
            {GPIO_CAP_V,   is_pwm ? (int) new_level : (now ? 1 : 0)},
            {GPIO_CAP_SRC, gpioCauseName(change.cause)}
        };
        out.push_back({now ? GPIO_CAP_VERB_WENT_ON : GPIO_CAP_VERB_WENT_OFF, payload});
    }
    else if (is_pwm && was && change.old_width != change.new_width)
    {
        Json_de payload =
        {
            {GPIO_CAP_V,   (int) change.new_width},
            {GPIO_CAP_SRC, gpioCauseName(change.cause)}
        };
        out.push_back({GPIO_CAP_VERB_CHANGED, payload});
    }

    return out;
}


/**
 * @brief one planned driver write from a gpio.<pin>.<verb> command.
 * WRITE_LEVEL: raw digital level in `value`. WRITE_PWM: `value` is the
 * frequency, `width` the duty. PULSE: assert on-level, wait `pulse_ms`,
 * restore (the worker owns the timing).
 */
typedef struct WRITE_OP
{
    enum Op { WRITE_LEVEL, WRITE_PWM, PULSE } op;
    uint value;
    uint width;
    uint pulse_ms;
} WRITE_OP;


/**
 * @brief the resource class a surface's kind advertises in "resources"
 * (TASK-PF-02) - the wire names the event_patterns "res" lists use.
 */
inline const char* gpioResClass (const PIN_SURFACE::Kind kind)
{
    switch (kind)
    {
        case PIN_SURFACE::DIGITAL_OUT: return GPIO_CAP_RES_OUT;
        case PIN_SURFACE::PWM_OUT:     return GPIO_CAP_RES_PWM;
        case PIN_SURFACE::INPUT_PIN:   return GPIO_CAP_RES_IN;
        case PIN_SURFACE::OTHER:
        default:                       return GPIO_CAP_RES_OTHER;
    }
}


/**
 * @brief TASK-PF-02: shrink a too-large gpio advert in place. Order per
 * the task spec: the per-pin actions go first (write/read stay - they
 * are the base surface), then "resources"; "event_patterns" has a fixed
 * size and "state" is the liveness surface, so both stay.
 * @return stages applied (0 = fits, 1 = actions dropped, 2 = +resources)
 */
inline uint gpioAdvertShrink (Json_de& advert, const size_t max_bytes)
{
    if (advert.dump().size() <= max_bytes) return 0;

    Json_de& actions = advert["actions"];
    if (actions.is_object())
    {
        for (auto it = actions.begin(); it != actions.end();)
        {
            if (it.key() == GPIO_CAP_ACTION_WRITE || it.key() == GPIO_CAP_ACTION_READ) ++it;
            else it = actions.erase(it);
        }
    }
    if (advert.dump().size() <= max_bytes) return 1;

    advert.erase("resources");
    return 2;
}


/**
 * @brief ns "gpio" advert. Wire names match the Phase-2 bridge and the v1
 * importer: write {pin, value, pwm?}, read {pin}. "pin" is a configured pin
 * name (-> n) or a GPIO number (-> p); names are listed in its desc since an
 * enum cannot also accept numbers. Per-pin do actions (GE-04) are added
 * for every surfaced output pin; pass an empty surfaces vector for the
 * base advert (the too-large fallback). The reserved payload_release pins
 * (empty set when none) stay out of the pin names and the state block
 * (TASK-EV-PAY). PF-02 adds "resources" + "event_patterns" so the dynamic
 * gpio.<pin>.<verb> surface is machine-readable; the desc text stays for
 * older GCSes.
 */
inline Json_de gpioBuildAdvert (const std::vector<GPIO>& pins,
                                const std::vector<PIN_SURFACE>& surfaces,
                                const std::set<std::string>& reserved_pins,
                                const std::string& ver,
                                std::vector<std::string>& warnings)
{
    std::string names;
    de::comm::CCapAdvert advert;
    advert.reset(GPIO_CAP_NS, "droneengage_rpi_gpio", ver);
    advert.desc("events: gpio.<pin>.went_on|went_off|changed {v,src}; commands: gpio.<pin>.on|off|toggle|pulse{ms}|set{v}");

    for (const GPIO& gpio : pins)
    {
        if (gpioPinIsReserved(gpio, reserved_pins)) continue;
        if (!gpio.pin_name.empty())
        {
            if (!names.empty()) names += ", ";
            names += gpio.pin_name;
        }
        if (gpioIsOutput(gpio))
        {
            const std::string d = "GPIO " + std::to_string(gpio.pin_number)
                + (gpio.pin_mode == PWM_OUTPUT ? " PWM width" : " level");
            advert.state(gpioStateKey(gpio).c_str(),
                de::comm::CCapParam(de::comm::CAP_TYPE_INT).desc(d.c_str()));
        }
        else if (gpio.pin_mode == INPUT)
        {
            const std::string d = "GPIO " + std::to_string(gpio.pin_number) + " input level";
            advert.state(gpioStateKey(gpio).c_str(),
                de::comm::CCapParam(de::comm::CAP_TYPE_INT).desc(d.c_str()));
        }
    }

    const std::string pin_desc = names.empty()
        ? "GPIO number"
        : "pin name (" + names + ") or GPIO number";

    const de::comm::CCapParam pin_param =
        de::comm::CCapParam(Json_de{de::comm::CAP_TYPE_STRING, de::comm::CAP_TYPE_INT})
            .desc(pin_desc.c_str());

    advert.action(GPIO_CAP_ACTION_WRITE, de::comm::CCapAction()
        .desc("set an output pin (value) or a PWM pin (value = frequency, pwm = width 0..1024)")
        .param(GPIO_CAP_PIN,   pin_param)
        .param(GPIO_CAP_VALUE, de::comm::CCapParam(de::comm::CAP_TYPE_INT).min(0))
        .param(GPIO_CAP_PWM,   de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .optional().min(0).max(MAX_PWM).desc("PWM width, PWM pins only")));
    advert.action(GPIO_CAP_ACTION_READ, de::comm::CCapAction()
        .desc("read an input pin")
        .param(GPIO_CAP_PIN, pin_param));

    // TASK-PF-02: the dynamic <pin>.<verb> surface in advert form.
    // "resources" lists the pins that have an event surface (events:true,
    // key not collided and not reserved); "event_patterns" mirrors the
    // gpioEdgeEvents / gpioPlanCommand verb tables - test_gpio_events
    // asserts they agree.
    const auto fact_pattern = []() {
        return de::comm::CCapEvent().kind(de::comm::CAP_KIND_FACT)
            .param(GPIO_CAP_V,   de::comm::CCapParam(de::comm::CAP_TYPE_INT)
                .desc("level for digital/input, width for PWM"))
            .param(GPIO_CAP_SRC, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
                .desc("the PIN_CHANGE cause"));
    };
    advert.eventPattern(("*." + std::string(GPIO_CAP_VERB_WENT_ON)).c_str(),  fact_pattern());
    advert.eventPattern(("*." + std::string(GPIO_CAP_VERB_WENT_OFF)).c_str(), fact_pattern());
    advert.eventPattern(("*." + std::string(GPIO_CAP_VERB_CHANGED)).c_str(),  fact_pattern().res({GPIO_CAP_RES_PWM}));
    advert.eventPattern(("*." + std::string(GPIO_CAP_VERB_ON)).c_str(),       de::comm::CCapEvent()
        .kind(de::comm::CAP_KIND_COMMAND).res({GPIO_CAP_RES_OUT, GPIO_CAP_RES_PWM}));
    advert.eventPattern(("*." + std::string(GPIO_CAP_VERB_OFF)).c_str(),      de::comm::CCapEvent()
        .kind(de::comm::CAP_KIND_COMMAND).res({GPIO_CAP_RES_OUT, GPIO_CAP_RES_PWM}));
    advert.eventPattern(("*." + std::string(GPIO_CAP_VERB_TOGGLE)).c_str(),   de::comm::CCapEvent()
        .kind(de::comm::CAP_KIND_COMMAND).res({GPIO_CAP_RES_OUT}));
    advert.eventPattern(("*." + std::string(GPIO_CAP_VERB_PULSE)).c_str(),    de::comm::CCapEvent()
        .kind(de::comm::CAP_KIND_COMMAND).res({GPIO_CAP_RES_OUT})
        .param(GPIO_CAP_MS, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .optional().min(1).max(GPIO_PULSE_MS_MAX)
            .desc("assert, wait, restore")));
    advert.eventPattern(("*." + std::string(GPIO_CAP_VERB_SET)).c_str(),      de::comm::CCapEvent()
        .kind(de::comm::CAP_KIND_COMMAND).res({GPIO_CAP_RES_PWM})
        .param(GPIO_CAP_V, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
            .min(0).max(MAX_PWM).desc("PWM width")));

    for (const PIN_SURFACE& surface : surfaces)
    {
        if (surface.key.empty() || !surface.events) continue;
        advert.resource(surface.key.c_str(), gpioResClass(surface.kind));
    }

    // one action per commandable config-time output pin (GE-04); the
    // reserved write/read names win, inputs and collided pins are skipped
    for (const PIN_SURFACE& surface : surfaces)
    {
        if (surface.key.empty()) continue;
        if (surface.kind != PIN_SURFACE::DIGITAL_OUT && surface.kind != PIN_SURFACE::PWM_OUT)
            continue;

        const GPIO* gpio = nullptr;
        for (const GPIO& g : pins)
        {
            if (g.pin_number == surface.pin_number) { gpio = &g; break; }
        }
        const std::string label = (gpio != nullptr && !gpio->pin_name.empty())
            ? "'" + gpio->pin_name + "'"
            : "GPIO " + std::to_string(surface.pin_number);

        if (surface.key == GPIO_CAP_ACTION_WRITE || surface.key == GPIO_CAP_ACTION_READ)
        {
            warnings.push_back("pin " + label + " collides with reserved action gpio."
                + surface.key + "; use gpio.write or events");
            continue;
        }

        if (surface.kind == PIN_SURFACE::DIGITAL_OUT)
        {
            const std::string d = "switch " + label + " on/off, or pulse it";
            advert.action(surface.key.c_str(), de::comm::CCapAction()
                .desc(d.c_str())
                .timeout_s(5)
                // TASK-PF-01: a per-pin action touches only this pin -
                // the supervisor may scope its claim to gpio.<key>
                .claim(de::comm::CAP_CLAIM_ACTION)
                .param(GPIO_CAP_ON,       de::comm::CCapParam(de::comm::CAP_TYPE_BOOL)
                    .desc("logical level (active_low aware)"))
                .param(GPIO_CAP_PULSE_MS, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
                    .optional().min(1).max(GPIO_PULSE_MS_MAX)
                    .desc("pulse instead: assert, wait, restore")));
        }
        else
        {
            const std::string d = "set PWM width of " + label + " (0 = off)";
            advert.action(surface.key.c_str(), de::comm::CCapAction()
                .desc(d.c_str())
                .claim(de::comm::CAP_CLAIM_ACTION)   // TASK-PF-01: per-pin claim scope
                .param(GPIO_CAP_PWM,   de::comm::CCapParam(de::comm::CAP_TYPE_INT)
                    .min(0).max(MAX_PWM))
                .param(GPIO_CAP_VALUE, de::comm::CCapParam(de::comm::CAP_TYPE_INT)
                    .optional().min(1).desc("frequency; default = configured")));
        }
    }

    return advert.getJSON();
}


/**
 * @brief the frequency a PWM command should use (0 = none available).
 * Resolution: an explicit frequency wins, then the live one, then the
 * configured on_freq - a legacy PORT_WRITE/gpio.write with v:0 zeroes
 * the live frequency, so the configured one keeps the pin usable (GF-05).
 */
inline uint gpioPwmFreq (const PIN_SURFACE& surface, const uint live_freq,
                         const int explicit_freq /* -1 = none */)
{
    if (explicit_freq > 0) return (uint) explicit_freq;
    if (live_freq > 0) return live_freq;
    return surface.on_freq;
}


/**
 * @brief command verb table: resolve a gpio.<pin>.<verb> command into a
 * driver write. Returns no value (why set) for inputs, notification
 * verbs, unknown verbs, bad payloads and unsupportable requests
 * (PWM on with no configured width, PWM on/set with no resolvable
 * frequency, missing set.v, bad pulse ms).
 */
inline std::optional<WRITE_OP> gpioPlanCommand (const PIN_SURFACE& surface,
                                              const GPIO& now,
                                              const std::string& verb,
                                              const Json_de& payload,
                                              std::string& why)
{
    if (surface.kind == PIN_SURFACE::INPUT_PIN)
    {
        why = "input pin takes no commands";
        return std::nullopt;
    }
    if (surface.kind != PIN_SURFACE::DIGITAL_OUT && surface.kind != PIN_SURFACE::PWM_OUT)
    {
        why = "unsupported pin mode";
        return std::nullopt;
    }

    if (surface.kind == PIN_SURFACE::DIGITAL_OUT)
    {
        if (verb == GPIO_CAP_VERB_ON || verb == GPIO_CAP_VERB_OFF)
        {
            return WRITE_OP{WRITE_OP::WRITE_LEVEL,
                            gpioRawFor(surface, verb == GPIO_CAP_VERB_ON), 0, 0};
        }
        if (verb == GPIO_CAP_VERB_TOGGLE)
        {
            return WRITE_OP{WRITE_OP::WRITE_LEVEL,
                            gpioRawFor(surface, !gpioLogical(surface, now.pin_value)), 0, 0};
        }
        if (verb == GPIO_CAP_VERB_PULSE)
        {
            uint pulse_ms = surface.pulse_ms;
            if (payload.contains(GPIO_CAP_MS))
            {
                if (!payload[GPIO_CAP_MS].is_number_integer()
                    || payload[GPIO_CAP_MS].get<int>() < 1
                    || payload[GPIO_CAP_MS].get<int>() > (int) GPIO_PULSE_MS_MAX)
                {
                    why = "pulse ms must be 1.." + std::to_string(GPIO_PULSE_MS_MAX);
                    return std::nullopt;
                }
                pulse_ms = payload[GPIO_CAP_MS].get<uint>();
            }
            return WRITE_OP{WRITE_OP::PULSE, 0, 0, pulse_ms};
        }
    }
    else
    {
        if (verb == GPIO_CAP_VERB_ON)
        {
            if (surface.on_width == 0)
            {
                why = "no configured width for pwm on";
                return std::nullopt;
            }
            const uint freq = gpioPwmFreq(surface, now.pin_value, -1);
            if (freq == 0)
            {
                why = "no frequency for pwm";
                return std::nullopt;
            }
            return WRITE_OP{WRITE_OP::WRITE_PWM, freq, surface.on_width, 0};
        }
        if (verb == GPIO_CAP_VERB_OFF)
        {
            // width 0 keeps a resolvable frequency; with none the write
            // is (0,0) - the pin is off either way
            return WRITE_OP{WRITE_OP::WRITE_PWM,
                            gpioPwmFreq(surface, now.pin_value, -1), 0, 0};
        }
        if (verb == GPIO_CAP_VERB_SET)
        {
            if (!payload.contains(GPIO_CAP_V) || !payload[GPIO_CAP_V].is_number_integer()
                || payload[GPIO_CAP_V].get<int>() < 0 || payload[GPIO_CAP_V].get<int>() > (int) MAX_PWM)
            {
                why = "set needs v 0.." + std::to_string(MAX_PWM);
                return std::nullopt;
            }
            const uint freq = gpioPwmFreq(surface, now.pin_value, -1);
            if (freq == 0)
            {
                why = "no frequency for pwm";
                return std::nullopt;
            }
            return WRITE_OP{WRITE_OP::WRITE_PWM, freq,
                            payload[GPIO_CAP_V].get<uint>(), 0};
        }
    }

    why = "unsupported verb";
    return std::nullopt;
}


/**
 * @brief a pulse restores only when no non-pulse write touched the pin
 * in between: equal generations mean nothing interrupted it (GF-04).
 */
inline bool gpioPulseShouldRestore (const uint64_t gen_at_assert, const uint64_t gen_now)
{
    return gen_at_assert == gen_now;
}


/**
 * @brief feed one raw input sample. The first sample returns
 * DEBOUNCE_BASELINE with the stable level set (stored silently, not an
 * edge); a new level must hold for debounce_ms (0 = immediate) before it
 * returns DEBOUNCE_EDGE.
 */
inline ENUM_DEBOUNCE_RESULT gpioDebounce (DEBOUNCE& debounce, const int raw,
                                          const uint64_t now_ms, const uint debounce_ms)
{
    const int level = (raw != 0) ? 1 : 0;

    if (debounce.stable < 0)
    {
        debounce.stable = level;
        debounce.candidate = -1;
        debounce.since_ms = now_ms;
        return DEBOUNCE_BASELINE;
    }

    if (level == debounce.stable)
    {
        debounce.candidate = -1;
        return DEBOUNCE_NONE;
    }

    if (level != debounce.candidate)
    {
        debounce.candidate = level;
        debounce.since_ms = now_ms;
    }

    if (debounce_ms > 0 && now_ms - debounce.since_ms < debounce_ms) return DEBOUNCE_NONE;

    debounce.stable = level;
    debounce.candidate = -1;
    return DEBOUNCE_EDGE;
}


/**
 * @brief dedupe key for the nonce rings (GF-06): "d|n", never n alone -
 * every producer uses the same "<ms>-<counter>" nonce format with its
 * own counter, so two different events can share a nonce; a
 * notification we emitted never shadows a command carrying the same
 * nonce either (their d differ).
 */
inline std::string gpioDedupeKey (const std::string& d, const std::string& n)
{
    return d + "|" + n;
}


/**
 * @brief bounded nonce dedupe ring: seen() checks membership, add()
 * inserts and evicts the oldest entry past the capacity. Thread-safe.
 */
class CNonceRing
{
    public:

        explicit CNonceRing (const size_t capacity) : m_capacity(capacity) {}

        bool seen (const std::string& nonce)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_set.count(nonce) > 0;
        }

        void add (const std::string& nonce)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (nonce.empty() || m_set.count(nonce) > 0) return;
            m_set.insert(nonce);
            m_order.push_back(nonce);
            while (m_order.size() > m_capacity)
            {
                m_set.erase(m_order.front());
                m_order.pop_front();
            }
        }

    private:

        const size_t m_capacity;
        std::mutex m_mutex;
        std::set<std::string> m_set;
        std::deque<std::string> m_order;
};


}
}

#endif
