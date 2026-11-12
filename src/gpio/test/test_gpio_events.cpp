/**
 * @file test_gpio_events.cpp
 * @brief GPIO-Events megaplan: pin surface model (keys, gating, polarity),
 *        gpio.<key>.<verb> name parsing, edge rules, command planning,
 *        nonce dedupe, input debounce and the pulse-restore rule. Pure
 *        logic, no WiringPi, no bus.
 */

#include <iostream>
#include <vector>

#include "../gpio_events.hpp"
#include "de_databus/cap_schema.hpp"

using namespace de::gpio;

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::cerr << "FAIL: " << msg << std::endl; ++failures; } } while(0)

static GPIO mkPin (uint n, uint mode, uint value, uint width,
                   const std::string& name, ENUM_GPIO_TYPE type = GENERIC)
{
    GPIO g;
    g.pin_number = n; g.pin_mode = mode; g.pin_value = value;
    g.pin_pwm_width = width; g.gpio_type = type; g.pin_name = name;
    return g;
}

static const PIN_SURFACE* findByPin (const std::vector<PIN_SURFACE>& surfaces, uint pin)
{
    for (const PIN_SURFACE& s : surfaces)
        if (s.pin_number == pin) return &s;
    return nullptr;
}

static const PIN_SURFACE* findByKey (const std::vector<PIN_SURFACE>& surfaces, const std::string& key)
{
    for (const PIN_SURFACE& s : surfaces)
        if (s.key == key) return &s;
    return nullptr;
}

static void testBuildSurfaces ()
{
    std::vector<std::string> warnings;

    // defaults: GENERIC events:true, SYSTEM events:false; kind from mode
    {
        const std::vector<GPIO> pins = {
            mkPin(2, OUTPUT, 1, 0, "power_led", SYSTEM),
            mkPin(3, OUTPUT, 1, 0, "camera_flash"),
            mkPin(18, PWM_OUTPUT, 100, 1000, ""),
            mkPin(21, INPUT, 0, 0, "button"),
            mkPin(22, OUTPUT, 0, 0, "Drop-Servo"),
        };
        const Json_de cfg = Json_de::array({
            {{"gpio", 2},   {"mode", 1}, {"value", 1}, {"gpio_type", 1}, {"name", "power_led"}},
            {{"gpio", 3},   {"mode", 1}, {"value", 1}, {"name", "camera_flash"}},
            {{"gpio", 18},  {"mode", 2}, {"value", 100}, {"width", 1000}},
            {{"gpio", 21},  {"mode", 0}, {"name", "button"}},
            {{"gpio", 22},  {"mode", 1}, {"name", "Drop-Servo"}},
        });

        warnings.clear();
        const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, {}, warnings);
        CHECK(warnings.empty(), "shipped config has no surface warnings");

        const PIN_SURFACE* power = findByPin(surfaces, 2);
        CHECK(power && power->key == "power_led" && !power->events, "SYSTEM pin defaults events:false");
        const PIN_SURFACE* flash = findByPin(surfaces, 3);
        CHECK(flash && flash->key == "camera_flash" && flash->events, "GENERIC pin defaults events:true");
        CHECK(flash && flash->kind == PIN_SURFACE::DIGITAL_OUT, "digital kind");
        CHECK(flash && flash->pulse_ms == 500 && flash->debounce_ms == 50 && !flash->active_low,
              "default pulse_ms/debounce_ms/active_low");
        const PIN_SURFACE* pwm = findByPin(surfaces, 18);
        CHECK(pwm && pwm->key == "gpio_18" && pwm->kind == PIN_SURFACE::PWM_OUT
              && pwm->on_width == 1000 && pwm->on_freq == 100,
              "PWM key fallback + on_width from width + on_freq from value");
        const PIN_SURFACE* button = findByPin(surfaces, 21);
        CHECK(button && button->kind == PIN_SURFACE::INPUT_PIN && button->key == "button", "input surface");
        const PIN_SURFACE* bad = findByPin(surfaces, 22);
        CHECK(bad && bad->key == "gpio_22", "invalid name falls back to gpio_<n>");
    }

    // explicit overrides both ways
    {
        const std::vector<GPIO> pins = {
            mkPin(2, OUTPUT, 1, 0, "power_led", SYSTEM),
            mkPin(3, OUTPUT, 0, 0, "relay"),
        };
        const Json_de cfg = Json_de::array({
            {{"gpio", 2}, {"mode", 1}, {"gpio_type", 1}, {"name", "power_led"}, {"events", true}},
            {{"gpio", 3}, {"mode", 1}, {"name", "relay"}, {"events", false},
             {"active_low", true}, {"pulse_ms", 300}, {"debounce_ms", 20}},
        });

        warnings.clear();
        const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, {}, warnings);
        CHECK(warnings.empty(), "valid overrides warn nothing");
        const PIN_SURFACE* power = findByPin(surfaces, 2);
        CHECK(power && power->events, "SYSTEM events:true override");
        const PIN_SURFACE* relay = findByPin(surfaces, 3);
        CHECK(relay && !relay->events && relay->active_low
              && relay->pulse_ms == 300 && relay->debounce_ms == 20, "explicit overrides apply");
    }

    // key collision: a pin named gpio_5 and the unnamed pin 5 - first wins
    {
        const std::vector<GPIO> pins = {
            mkPin(7, OUTPUT, 0, 0, "gpio_5"),
            mkPin(5, OUTPUT, 0, 0, ""),
        };
        const Json_de cfg = Json_de::array({
            {{"gpio", 7}, {"mode", 1}, {"name", "gpio_5"}},
            {{"gpio", 5}, {"mode", 1}},
        });

        warnings.clear();
        const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, {}, warnings);
        const PIN_SURFACE* first  = findByPin(surfaces, 7);
        const PIN_SURFACE* second = findByPin(surfaces, 5);
        CHECK(first && first->key == "gpio_5", "first pin keeps the key");
        CHECK(second && second->key.empty(), "colliding pin loses its key");
        CHECK(warnings.size() == 1, "collision warns once");
    }

    // bad option types/ranges fall back with a warning; pin not dropped
    {
        const std::vector<GPIO> pins = {
            mkPin(3, OUTPUT, 0, 0, "led"),
            mkPin(4, INPUT, 0, 0, "btn"),
        };
        const Json_de cfg = Json_de::array({
            {{"gpio", 3}, {"mode", 1}, {"name", "led"},
             {"events", "yes"}, {"active_low", 1}, {"pulse_ms", 9000}, {"width", -3}},
            {{"gpio", 4}, {"mode", 0}, {"name", "btn"}, {"debounce_ms", "fifty"}},
        });

        warnings.clear();
        const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, {}, warnings);
        const PIN_SURFACE* led = findByPin(surfaces, 3);
        const PIN_SURFACE* btn = findByPin(surfaces, 4);
        CHECK(led && btn, "bad options never drop a pin");
        CHECK(led && led->events && !led->active_low && led->pulse_ms == 500 && led->on_width == 0,
              "bad options fall back to defaults");
        CHECK(btn && btn->debounce_ms == 50, "bad debounce falls back");
        CHECK(warnings.size() == 5, "each bad option warns, got " + std::to_string(warnings.size()));
    }

    // PWM "value" (frequency) parses into on_freq; bad values warn, keep 0
    {
        const std::vector<GPIO> pins = {
            mkPin(18, PWM_OUTPUT, 100, 1000, "servo"),
            mkPin(19, PWM_OUTPUT, 0, 0, ""),
            mkPin(20, PWM_OUTPUT, 0, 0, ""),
        };
        const Json_de cfg = Json_de::array({
            {{"gpio", 18}, {"mode", 2}, {"value", 50}, {"width", 1000}, {"name", "servo"}},
            {{"gpio", 19}, {"mode", 2}, {"value", "fifty"}},
            {{"gpio", 20}, {"mode", 2}, {"value", -5}},
        });

        warnings.clear();
        const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, {}, warnings);
        const PIN_SURFACE* servo = findByPin(surfaces, 18);
        CHECK(servo && servo->on_freq == 50, "PWM config 'value' -> on_freq");
        const PIN_SURFACE* bad_type = findByPin(surfaces, 19);
        const PIN_SURFACE* negative = findByPin(surfaces, 20);
        CHECK(bad_type && bad_type->on_freq == 0, "bad 'value' type -> on_freq 0");
        CHECK(negative && negative->on_freq == 0, "negative 'value' -> on_freq 0");
        CHECK(warnings.size() == 2, "bad PWM 'value' warns, got " + std::to_string(warnings.size()));
    }
}

static void testLogicalAndRaw ()
{
    PIN_SURFACE s;
    s.pin_number = 3; s.key = "led"; s.events = true;
    s.active_low = false; s.on_width = 0; s.on_freq = 0;
    s.pulse_ms = 500; s.debounce_ms = 50;
    s.kind = PIN_SURFACE::DIGITAL_OUT;

    CHECK(gpioLogical(s, 1) && !gpioLogical(s, 0), "active-high logical");
    CHECK(gpioRawFor(s, true) == 1 && gpioRawFor(s, false) == 0, "active-high raw");

    s.active_low = true;
    CHECK(!gpioLogical(s, 1) && gpioLogical(s, 0), "active-low logical");
    CHECK(gpioRawFor(s, true) == 0 && gpioRawFor(s, false) == 1, "active-low raw");

    s.kind = PIN_SURFACE::INPUT_PIN;
    CHECK(gpioLogical(s, 0) && !gpioLogical(s, 1), "active-low input");

    s.active_low = false;
    s.kind = PIN_SURFACE::PWM_OUT;
    CHECK(gpioLogical(s, 512) && !gpioLogical(s, 0), "PWM logical is width > 0");
}

static void testParseEventName ()
{
    std::string key, verb;

    CHECK(gpioParseEventName("gpio.led.on", key, verb)
          && key == "led" && verb == "on", "gpio.led.on parses");
    CHECK(gpioParseEventName("gpio.gpio_18.set", key, verb)
          && key == "gpio_18" && verb == "set", "gpio.gpio_18.set parses");
    CHECK(gpioParseEventName("gpio.led.went_on", key, verb)
          && key == "led" && verb == "went_on", "notification name parses too");

    CHECK(!gpioParseEventName("gpio.led", key, verb), "gpio.led rejected");
    CHECK(!gpioParseEventName("gpio.Led.on", key, verb), "gpio.Led.on rejected (case)");
    CHECK(!gpioParseEventName("gpio.led.on.x", key, verb), "gpio.led.on.x rejected");
    CHECK(!gpioParseEventName("sdr.led.on", key, verb), "sdr.led.on rejected");
    CHECK(!gpioParseEventName("gpio..on", key, verb), "empty key rejected");
    CHECK(!gpioParseEventName("gpio.led.", key, verb), "empty verb rejected");
    CHECK(!gpioParseEventName("", key, verb), "empty rejected");
}

static PIN_SURFACE mkSurface (uint pin, PIN_SURFACE::Kind kind,
                              const std::string& key = "pin",
                              bool active_low = false, uint on_width = 0,
                              uint on_freq = 0)
{
    PIN_SURFACE s;
    s.pin_number = pin; s.kind = kind; s.key = key;
    s.events = true; s.active_low = active_low; s.on_width = on_width;
    s.on_freq = on_freq;
    s.pulse_ms = 500; s.debounce_ms = 50;
    return s;
}

static PIN_CHANGE mkChange (uint pin, uint mode, uint old_value, uint new_value,
                            uint old_width, uint new_width,
                            ENUM_GPIO_CAUSE cause = CAUSE_LEGACY)
{
    PIN_CHANGE c;
    c.pin = pin; c.mode = mode;
    c.old_value = old_value; c.new_value = new_value;
    c.old_width = old_width; c.new_width = new_width;
    c.cause = cause;
    c.changed = (new_value != old_value) || (new_width != old_width);
    return c;
}

static void testEdgeEvents ()
{
    const PIN_SURFACE digital = mkSurface(3, PIN_SURFACE::DIGITAL_OUT, "led");

    // digital on/off: exactly one edge event each
    {
        const auto ev = gpioEdgeEvents(digital, mkChange(3, OUTPUT, 0, 1, 0, 0, CAUSE_INVOKE));
        CHECK(ev.size() == 1 && ev[0].first == "went_on"
              && ev[0].second["v"] == 1 && ev[0].second["src"] == "invoke",
              "digital 0->1: went_on {v:1,src:invoke}");
    }
    {
        const auto ev = gpioEdgeEvents(digital, mkChange(3, OUTPUT, 1, 0, 0, 0));
        CHECK(ev.size() == 1 && ev[0].first == "went_off"
              && ev[0].second["v"] == 0 && ev[0].second["src"] == "legacy",
              "digital 1->0: went_off {v:0,src:legacy}");
    }

    // no-op write: nothing
    CHECK(gpioEdgeEvents(digital, mkChange(3, OUTPUT, 1, 1, 0, 0)).empty(),
          "digital no-op write emits nothing");

    // GF-04: the observer now also sees writes that changed nothing
    // (changed=false); they must produce no events
    {
        const PIN_CHANGE noop = mkChange(3, OUTPUT, 1, 1, 0, 0, CAUSE_INVOKE);
        CHECK(!noop.changed, "no-op write is flagged changed=false");
        CHECK(gpioEdgeEvents(digital, noop).empty(),
              "changed=false yields no events");
    }

    // active_low: physical 1->0 is a logical went_on
    {
        const PIN_SURFACE low = mkSurface(3, PIN_SURFACE::DIGITAL_OUT, "relay", true);
        const auto ev = gpioEdgeEvents(low, mkChange(3, OUTPUT, 1, 0, 0, 0));
        CHECK(ev.size() == 1 && ev[0].first == "went_on" && ev[0].second["v"] == 1,
              "active_low 1->0 is went_on");
    }

    // PWM: width 0->w went_on {v:w}, w->0 went_off, w1->w2 changed, w->w none
    {
        const PIN_SURFACE pwm = mkSurface(18, PIN_SURFACE::PWM_OUT, "gpio_18");
        auto ev = gpioEdgeEvents(pwm, mkChange(18, PWM_OUTPUT, 100, 100, 0, 512, CAUSE_EVENT));
        CHECK(ev.size() == 1 && ev[0].first == "went_on" && ev[0].second["v"] == 512
              && ev[0].second["src"] == "event", "PWM 0->512 went_on {v:512,src:event}");
        ev = gpioEdgeEvents(pwm, mkChange(18, PWM_OUTPUT, 100, 100, 512, 0));
        CHECK(ev.size() == 1 && ev[0].first == "went_off" && ev[0].second["v"] == 0,
              "PWM 512->0 went_off");
        ev = gpioEdgeEvents(pwm, mkChange(18, PWM_OUTPUT, 100, 100, 512, 800));
        CHECK(ev.size() == 1 && ev[0].first == "changed" && ev[0].second["v"] == 800,
              "PWM 512->800 changed {v:800}");
        CHECK(gpioEdgeEvents(pwm, mkChange(18, PWM_OUTPUT, 100, 100, 512, 512)).empty(),
              "PWM same width emits nothing");
    }

    // input edges, active_low aware
    {
        const PIN_SURFACE in = mkSurface(21, PIN_SURFACE::INPUT_PIN, "button");
        const auto ev = gpioEdgeEvents(in, mkChange(21, INPUT, 0, 1, 0, 0, CAUSE_INPUT));
        CHECK(ev.size() == 1 && ev[0].first == "went_on" && ev[0].second["src"] == "input",
              "input edge went_on {src:input}");
    }
}

static void testNonceRing ()
{
    CNonceRing ring(3);
    CHECK(!ring.seen("a"), "empty ring misses");
    ring.add("a"); ring.add("b"); ring.add("c");
    CHECK(ring.seen("a") && ring.seen("b") && ring.seen("c"), "added nonces seen");
    ring.add("d");
    CHECK(!ring.seen("a") && ring.seen("d"), "oldest evicted past capacity");
    ring.add("");
    CHECK(ring.seen("d"), "empty nonce is not added");
}

/**
 * @brief GF-06: rings dedupe on "d|n", not n alone. Two different event
 * names sharing a nonce are both accepted; the same d|n twice is a
 * re-delivery and drops; an emitted gpio.led.went_on|N does not block an
 * inbound gpio.led.on|N.
 */
static void testDedupeKey ()
{
    const std::string nonce = "1700000000000-7";

    CNonceRing emitted(8);
    CNonceRing inbound(8);

    // our own notification is remembered under its d|n; a command with
    // the same nonce but a different name is not our echo
    emitted.add(gpioDedupeKey("gpio.led.went_on", nonce));
    CHECK(emitted.seen(gpioDedupeKey("gpio.led.went_on", nonce)),
          "emitted d|n is remembered");
    CHECK(!emitted.seen(gpioDedupeKey("gpio.led.on", nonce))
          && !inbound.seen(gpioDedupeKey("gpio.led.on", nonce)),
          "emitted gpio.led.went_on|N does not block inbound gpio.led.on|N");

    // inbound: same d|n twice drops, a different d with the same n passes
    inbound.add(gpioDedupeKey("gpio.led.on", nonce));
    CHECK(inbound.seen(gpioDedupeKey("gpio.led.on", nonce)),
          "same d|n drops on re-delivery");
    CHECK(!inbound.seen(gpioDedupeKey("gpio.relay.on", nonce)),
          "different d with the same n still accepted");
}

static void testPlanCommand ()
{
    std::string why;
    std::optional<WRITE_OP> op;

    const PIN_SURFACE digital = mkSurface(3, PIN_SURFACE::DIGITAL_OUT, "led");
    const PIN_SURFACE low     = mkSurface(4, PIN_SURFACE::DIGITAL_OUT, "relay", true);
    const PIN_SURFACE pwm     = mkSurface(18, PIN_SURFACE::PWM_OUT, "gpio_18", false, 1000);
    const PIN_SURFACE pwm0    = mkSurface(19, PIN_SURFACE::PWM_OUT, "gpio_19", false, 0);
    const PIN_SURFACE input   = mkSurface(21, PIN_SURFACE::INPUT_PIN, "button");

    const GPIO off_pin  = mkPin(3,  OUTPUT, 0, 0,    "led");
    const GPIO on_pin   = mkPin(3,  OUTPUT, 1, 0,    "led");
    const GPIO pwm_pin  = mkPin(18, PWM_OUTPUT, 50, 300, "gpio_18"); // pin_value = frequency

    // digital on/off -> raw level
    op = gpioPlanCommand(digital, off_pin, "on", Json_de::object(), why);
    CHECK(op && op->op == WRITE_OP::WRITE_LEVEL && op->value == 1, "digital on -> raw 1");
    op = gpioPlanCommand(digital, on_pin, "off", Json_de::object(), why);
    CHECK(op && op->op == WRITE_OP::WRITE_LEVEL && op->value == 0, "digital off -> raw 0");
    op = gpioPlanCommand(low, off_pin, "on", Json_de::object(), why);
    CHECK(op && op->value == 0, "active_low on -> raw 0");

    // toggle reads the driver state
    op = gpioPlanCommand(digital, off_pin, "toggle", Json_de::object(), why);
    CHECK(op && op->op == WRITE_OP::WRITE_LEVEL && op->value == 1, "toggle off pin -> on");
    op = gpioPlanCommand(digital, on_pin, "toggle", Json_de::object(), why);
    CHECK(op && op->value == 0, "toggle on pin -> off");

    // pulse: default from surface, ms override, bad ms rejected
    op = gpioPlanCommand(digital, off_pin, "pulse", Json_de::object(), why);
    CHECK(op && op->op == WRITE_OP::PULSE && op->pulse_ms == 500, "pulse default 500");
    op = gpioPlanCommand(digital, off_pin, "pulse", {{"ms", 300}}, why);
    CHECK(op && op->op == WRITE_OP::PULSE && op->pulse_ms == 300, "pulse ms 300");
    CHECK(!gpioPlanCommand(digital, off_pin, "pulse", {{"ms", 0}}, why), "pulse ms 0 rejected");
    CHECK(!gpioPlanCommand(digital, off_pin, "pulse", {{"ms", 5000}}, why), "pulse ms >4000 rejected");
    CHECK(!gpioPlanCommand(digital, off_pin, "pulse", {{"ms", "300"}}, why), "pulse ms wrong type rejected");

    // PWM: on needs on_width; off keeps freq; set needs v
    op = gpioPlanCommand(pwm, pwm_pin, "on", Json_de::object(), why);
    CHECK(op && op->op == WRITE_OP::WRITE_PWM && op->value == 50 && op->width == 1000,
          "pwm on -> freq kept + on_width");
    CHECK(!gpioPlanCommand(pwm0, pwm_pin, "on", Json_de::object(), why), "pwm on without width rejected");
    op = gpioPlanCommand(pwm, pwm_pin, "off", Json_de::object(), why);
    CHECK(op && op->op == WRITE_OP::WRITE_PWM && op->value == 50 && op->width == 0, "pwm off -> width 0");
    op = gpioPlanCommand(pwm, pwm_pin, "set", {{"v", 512}}, why);
    CHECK(op && op->width == 512, "pwm set 512");
    CHECK(!gpioPlanCommand(pwm, pwm_pin, "set", Json_de::object(), why), "pwm set without v rejected");
    CHECK(!gpioPlanCommand(pwm, pwm_pin, "set", {{"v", -1}}, why), "pwm set v<0 rejected");
    CHECK(!gpioPlanCommand(pwm, pwm_pin, "set", {{"v", 2000}}, why), "pwm set v>1024 rejected");

    // inputs take no verbs
    CHECK(!gpioPlanCommand(input, off_pin, "on", Json_de::object(), why), "input on rejected");
    CHECK(!gpioPlanCommand(input, off_pin, "pulse", Json_de::object(), why), "input pulse rejected");

    // notification verbs and unknown verbs are not commands
    for (const char* verb : {"went_on", "went_off", "changed", "blink", "set", "write"})
    {
        if (std::string(verb) == "set") continue; // 'set' is a PWM verb; check on digital below
        CHECK(!gpioPlanCommand(digital, off_pin, verb, Json_de::object(), why),
              std::string("digital verb rejected: ") + verb);
    }
    CHECK(!gpioPlanCommand(digital, off_pin, "set", {{"v", 1}}, why), "digital set rejected");
    CHECK(!gpioPlanCommand(pwm, pwm_pin, "toggle", Json_de::object(), why), "pwm toggle rejected");
    CHECK(!gpioPlanCommand(pwm, pwm_pin, "pulse", Json_de::object(), why), "pwm pulse rejected");
}

/**
 * @brief GF-05: a legacy PORT_WRITE/gpio.write with v:0 stores frequency
 * 0. gpioPwmFreq falls back to the configured on_freq; with no frequency
 * at all on/set are rejected while off still plans (0,0).
 */
static void testPwmFreq ()
{
    std::string why;
    std::optional<WRITE_OP> op;

    const PIN_SURFACE pwm50    = mkSurface(18, PIN_SURFACE::PWM_OUT, "gpio_18", false, 1000, 50);
    const PIN_SURFACE pwm_nofreq = mkSurface(19, PIN_SURFACE::PWM_OUT, "gpio_19", false, 1000, 0);
    const GPIO pwm_live  = mkPin(18, PWM_OUTPUT, 60, 300, "gpio_18"); // pin_value = frequency
    const GPIO pwm_dead  = mkPin(18, PWM_OUTPUT, 0,  0,   "gpio_18"); // after a legacy v:0 write

    // resolution: explicit > live > configured on_freq
    CHECK(gpioPwmFreq(pwm50, 0, -1) == 50, "live 0 -> configured on_freq");
    CHECK(gpioPwmFreq(pwm50, 60, -1) == 60, "live freq wins over on_freq");
    CHECK(gpioPwmFreq(pwm50, 60, 100) == 100, "explicit freq wins");
    CHECK(gpioPwmFreq(pwm50, 0, 100) == 100, "explicit freq wins over on_freq");
    CHECK(gpioPwmFreq(pwm_nofreq, 0, -1) == 0, "no frequency anywhere -> 0");
    CHECK(gpioPwmFreq(pwm_nofreq, 0, 0) == 0, "explicit 0 means none");

    // after a legacy off the configured frequency plans the writes
    op = gpioPlanCommand(pwm50, pwm_dead, "on", Json_de::object(), why);
    CHECK(op && op->op == WRITE_OP::WRITE_PWM && op->value == 50 && op->width == 1000,
          "pwm on after legacy off -> configured freq + on_width");
    op = gpioPlanCommand(pwm50, pwm_dead, "set", {{"v", 512}}, why);
    CHECK(op && op->value == 50 && op->width == 512, "pwm set after legacy off -> configured freq");
    op = gpioPlanCommand(pwm50, pwm_dead, "off", Json_de::object(), why);
    CHECK(op && op->value == 50 && op->width == 0, "pwm off keeps the configured freq");

    // a live frequency still beats the configured one
    op = gpioPlanCommand(pwm50, pwm_live, "on", Json_de::object(), why);
    CHECK(op && op->value == 60 && op->width == 1000, "pwm on -> live freq over on_freq");

    // no frequency at all: on/set rejected, off still planned as (0,0)
    CHECK(!gpioPlanCommand(pwm_nofreq, pwm_dead, "on", Json_de::object(), why)
          && why == "no frequency for pwm", "pwm on with no freq rejected + why");
    CHECK(!gpioPlanCommand(pwm_nofreq, pwm_dead, "set", {{"v", 10}}, why)
          && why == "no frequency for pwm", "pwm set with no freq rejected + why");
    op = gpioPlanCommand(pwm_nofreq, pwm_dead, "off", Json_de::object(), why);
    CHECK(op && op->op == WRITE_OP::WRITE_PWM && op->value == 0 && op->width == 0,
          "pwm off with no freq still plans (0,0)");
}

static void testPinActionsAdvert ()
{
    std::string err;
    std::vector<std::string> warnings;

    const std::vector<GPIO> pins = {
        mkPin(2,  OUTPUT,     1, 0,    "power_led", SYSTEM),
        mkPin(3,  OUTPUT,     1, 0,    "camera_flash"),
        mkPin(18, PWM_OUTPUT, 100, 1000, ""),
        mkPin(21, INPUT,      0, 0,    "button"),
        mkPin(5,  OUTPUT,     0, 0,    "gpio_4"),   // collides with pin 4
        mkPin(4,  OUTPUT,     0, 0,    ""),
        mkPin(9,  OUTPUT,     0, 0,    "write"),    // reserved action name
    };
    const Json_de cfg = Json_de::array({
        {{"gpio", 2},  {"mode", 1}, {"gpio_type", 1}, {"name", "power_led"}},
        {{"gpio", 3},  {"mode", 1}, {"name", "camera_flash"}},
        {{"gpio", 18}, {"mode", 2}, {"value", 100}, {"width", 1000}},
        {{"gpio", 21}, {"mode", 0}, {"name", "button"}},
        {{"gpio", 5},  {"mode", 1}, {"name", "gpio_4"}},
        {{"gpio", 4},  {"mode", 1}},
        {{"gpio", 9},  {"mode", 1}, {"name", "write"}},
    });

    warnings.clear();
    const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, {}, warnings);
    const Json_de advert = gpioBuildAdvert(pins, surfaces, {}, "1.6.4", warnings);
    CHECK(de::comm::capValidateAdvert(advert, err), "pin-action advert validates: " + err);

    const Json_de& actions = advert["actions"];
    CHECK(actions.contains("power_led"), "SYSTEM pin action present (not gated by events)");
    CHECK(actions.contains("camera_flash"), "digital pin action present");
    CHECK(actions.contains("gpio_18"), "PWM pin action present");
    CHECK(!actions.contains("button"), "input pin has no action");
    // pin 5 is first in config order and wins the "gpio_4" key; the
    // colliding pin 4 produces no second action
    CHECK(actions.contains("gpio_4") && actions.size() == 6,
          "collision loser adds no action, count " + std::to_string(actions.size()));
    // the pin named "write" gets no per-pin action: the reserved base
    // action wins and is untouched
    CHECK(actions["write"]["params"].contains("pin"), "reserved name keeps the base write action");

    const Json_de& flash = actions["camera_flash"];
    CHECK(flash["timeout_s"] == 5, "digital action timeout_s 5");
    CHECK(flash["params"]["on"]["type"] == "bool", "on is bool");
    CHECK(!flash["params"]["on"].value("optional", false), "on is required");
    CHECK(flash["params"]["pulse_ms"].value("optional", false)
          && flash["params"]["pulse_ms"]["max"] == 4000, "pulse_ms optional 1..4000");

    const Json_de& pwm_act = actions["gpio_18"];
    CHECK(pwm_act["params"]["pwm"]["type"] == "int"
          && !pwm_act["params"]["pwm"].value("optional", false), "pwm required int");
    CHECK(pwm_act["params"]["pwm"]["max"] == 1024, "pwm max 1024");
    CHECK(pwm_act["params"]["value"].value("optional", false), "value optional");

    // TASK-PF-01: every per-pin action claims only its own pin;
    // write/read keep the namespace claim (no "claim" key at all)
    int per_pin = 0;
    for (auto it = actions.begin(); it != actions.end(); ++it)
    {
        if (it.key() == "write" || it.key() == "read")
        {
            CHECK(!it.value().contains("claim"),
                  it.key() + " keeps the namespace claim");
            continue;
        }
        CHECK(it.value().value("claim", "") == "action",
              it.key() + " claims only its pin");
        ++per_pin;
    }
    CHECK(per_pin == 4, "four per-pin actions flagged, got "
          + std::to_string(per_pin));

    CHECK(warnings.size() == 2, "collision + reserved warnings, got "
          + std::to_string(warnings.size()));

    // too-large advert falls back to the base actions
    {
        std::vector<GPIO> many_pins;
        Json_de many_cfg = Json_de::array();
        for (int i = 0; i < 54; ++i)
        {
            char name[40];
            snprintf(name, sizeof(name), "pin_number_with_a_long_name_%02d", i);
            many_pins.push_back(mkPin(i, OUTPUT, 0, 0, name));
            many_cfg.push_back({{"gpio", i}, {"mode", 1}, {"name", name}});
        }
        warnings.clear();
        const std::vector<PIN_SURFACE> many = gpioBuildSurfaces(many_cfg, many_pins, {}, warnings);
        const Json_de full = gpioBuildAdvert(many_pins, many, {}, "1.6.4", warnings);
        CHECK(full.dump().size() > CAP_ADVERT_MAX_BYTES - 256,
              "54 named pins overflow the advert size: " + std::to_string(full.dump().size()));
        const Json_de base = gpioBuildAdvert(many_pins, {}, {}, "1.6.4", warnings);
        CHECK(de::comm::capValidateAdvert(base, err), "fallback advert validates: " + err);
        CHECK(base.dump().size() <= CAP_ADVERT_MAX_BYTES, "fallback fits");
        CHECK(base["actions"].size() == 2, "fallback keeps write+read only");
    }

    // PF-02 size guard: the shrink keeps "resources" when the per-pin
    // actions alone blow the cap; they go only when even then it does not
    // fit. "event_patterns" (fixed size) and write/read stay either way
    {
        std::vector<GPIO> many_pins;
        Json_de many_cfg = Json_de::array();
        for (int i = 0; i < 200; ++i)
        {
            char name[40];
            snprintf(name, sizeof(name), "pin_%03d", i);
            many_pins.push_back(mkPin(i, OUTPUT, 0, 0, name));
            many_cfg.push_back({{"gpio", i}, {"mode", 1}, {"name", name}});
        }
        warnings.clear();
        const std::vector<PIN_SURFACE> many = gpioBuildSurfaces(many_cfg, many_pins, {}, warnings);
        const Json_de full = gpioBuildAdvert(many_pins, many, {}, "1.6.4", warnings);
        CHECK(full.dump().size() > CAP_ADVERT_MAX_BYTES - 256,
              "200 pins overflow the advert: " + std::to_string(full.dump().size()));

        Json_de shrunk = full;
        const uint stages = gpioAdvertShrink(shrunk, CAP_ADVERT_MAX_BYTES - 256);
        CHECK(stages >= 1 && shrunk["actions"].size() == 2
              && shrunk["actions"].contains("write") && shrunk["actions"].contains("read"),
              "stage 1 drops the per-pin actions, keeps write+read");
        CHECK(shrunk.contains("event_patterns"), "event_patterns are never dropped");
        CHECK(shrunk.contains("resources") == (stages < 2),
              "resources survive stage 1, go at stage 2");
        CHECK(de::comm::capValidateAdvert(shrunk, err),
              "shrunk advert validates: " + err);

        // a tiny forced cap exercises stage 2 deterministically
        Json_de shrunk2 = full;
        CHECK(gpioAdvertShrink(shrunk2, 2000) == 2 && !shrunk2.contains("resources"),
              "forced cap drops resources after actions");
        CHECK(shrunk2.contains("event_patterns") && shrunk2["actions"].size() == 2,
              "stage 2 still keeps patterns + write/read");
        CHECK(de::comm::capValidateAdvert(shrunk2, err),
              "stage-2 advert validates: " + err);
    }
}

/**
 * @brief TASK-PF-02: the advert's "resources" + "event_patterns" must
 * agree with the gpioEdgeEvents / gpioPlanCommand tables - a command
 * verb's "res" is exactly the kinds that accept it, a fact verb's the
 * kinds that can emit it. resources lists only event-enabled,
 * non-collided surfaces.
 */
static void testAdvertEventPatterns ()
{
    std::vector<std::string> warnings;
    std::string err;

    const std::vector<GPIO> pins = {
        mkPin(3,  OUTPUT,     0, 0,    "led"),
        mkPin(18, PWM_OUTPUT, 100, 1000, "servo"),
        mkPin(21, INPUT,      0, 0,    "btn"),
        mkPin(4,  OUTPUT,     0, 0,    "quiet"),   // events:false below
        mkPin(5,  OUTPUT,     0, 0,    "gpio_6"),  // wins "gpio_6" (config order)
        mkPin(6,  OUTPUT,     0, 0,    ""),        // collides -> no surface
    };
    const Json_de cfg = Json_de::array({
        {{"gpio", 3},  {"mode", 1}, {"name", "led"}},
        {{"gpio", 18}, {"mode", 2}, {"value", 50}, {"width", 1000}, {"name", "servo"}},
        {{"gpio", 21}, {"mode", 0}, {"name", "btn"}},
        {{"gpio", 4},  {"mode", 1}, {"name", "quiet"}, {"events", false}},
        {{"gpio", 5},  {"mode", 1}, {"name", "gpio_6"}},
        {{"gpio", 6},  {"mode", 1}},
    });

    warnings.clear();
    const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, {}, warnings);
    const Json_de advert = gpioBuildAdvert(pins, surfaces, {}, "1.6.4", warnings);
    CHECK(de::comm::capValidateAdvert(advert, err), "pattern advert validates: " + err);

    // resources = the event-enabled, non-collided surfaces
    CHECK(advert["resources"] == Json_de({{"led","out"},{"servo","pwm"},{"btn","in"},{"gpio_6","out"}}),
          "resources list every surfaced pin: " + advert["resources"].dump());
    CHECK(!advert["resources"].contains("quiet"), "events:false pin absent from resources");
    // the desc text stays for older GCSes
    CHECK(advert["desc"].get<std::string>().find("went_on") != std::string::npos,
          "desc keeps the pattern text");

    using de::comm::capMatchEventPattern;
    const auto fact = [&](const char* key, const char* verb) {
        return capMatchEventPattern(advert, key, verb, "fact") != nullptr;
    };
    const auto cmd = [&](const char* key, const char* verb) {
        return capMatchEventPattern(advert, key, verb, "command") != nullptr;
    };

    const PIN_SURFACE* led   = findByKey(surfaces, "led");
    const PIN_SURFACE* servo = findByKey(surfaces, "servo");
    const PIN_SURFACE* btn   = findByKey(surfaces, "btn");

    // facts: every verb gpioEdgeEvents can emit for a surface is an
    // advertised fact pattern covering that surface's class
    for (const auto& ev : gpioEdgeEvents(*led, mkChange(3, OUTPUT, 0, 1, 0, 0)))
        CHECK(fact("led", ev.first.c_str()), "led emits advertised fact " + ev.first);
    for (const auto& ev : gpioEdgeEvents(*btn, mkChange(21, INPUT, 0, 1, 0, 0, CAUSE_INPUT)))
        CHECK(fact("btn", ev.first.c_str()), "btn emits advertised fact " + ev.first);
    auto pwm_evs = gpioEdgeEvents(*servo, mkChange(18, PWM_OUTPUT, 100, 100, 0, 512));
    for (const auto& ev : gpioEdgeEvents(*servo, mkChange(18, PWM_OUTPUT, 100, 100, 512, 800)))
        pwm_evs.push_back(ev);
    for (const auto& ev : pwm_evs)
        CHECK(fact("servo", ev.first.c_str()), "servo emits advertised fact " + ev.first);
    CHECK(fact("led", "went_on") && fact("led", "went_off") && !fact("led", "changed"),
          "digital facts: went_on/went_off, no changed");
    CHECK(fact("btn", "went_on") && fact("btn", "went_off") && !fact("btn", "changed"),
          "input facts: went_on/went_off, no changed");
    CHECK(fact("servo", "went_on") && fact("servo", "went_off") && fact("servo", "changed"),
          "pwm facts: all three");

    // commands: gpioPlanCommand's accept/reject per kind is exactly the
    // pattern's "res" whitelist; inputs take none
    const GPIO off_pin = mkPin(3, OUTPUT, 0, 0, "led");
    const GPIO pwm_pin = mkPin(18, PWM_OUTPUT, 50, 300, "servo");
    const GPIO in_pin  = mkPin(21, INPUT, 0, 0, "btn");
    const struct { const PIN_SURFACE* s; const GPIO* g; const char* key; } probes[] = {
        {led, &off_pin, "led"}, {servo, &pwm_pin, "servo"}, {btn, &in_pin, "btn"},
    };
    const Json_de payloads = {
        {"on",     Json_de::object()},
        {"off",    Json_de::object()},
        {"toggle", Json_de::object()},
        {"pulse",  Json_de::object()},
        {"set",    {{"v", 512}}},
    };
    std::string why;
    for (const auto& p : probes)
    {
        for (auto it = payloads.begin(); it != payloads.end(); ++it)
        {
            const bool accepts =
                gpioPlanCommand(*p.s, *p.g, it.key(), it.value(), why).has_value();
            CHECK(accepts == cmd(p.key, it.key().c_str()),
                  std::string("advert/table disagree on ") + p.key + "." + it.key());
        }
    }

    // an unsurfaced key matches nothing while "resources" is present
    CHECK(!fact("nosuch", "went_on") && !cmd("nosuch", "on"),
          "unknown key matches no pattern");
    // a fact verb is not a command and vice versa
    CHECK(!cmd("led", "went_on") && !fact("led", "on"),
          "kinds do not cross");
}

/**
 * @brief TASK-EV-PAY: the payload_release pin is not a gpio resource -
 * no surface key, no events, no per-pin action, out of the advert's pin
 * names and state, and flagged reserved for the invoke guard.
 */
static void testReservedReleasePin ()
{
    std::vector<std::string> warnings;
    std::string err;
    std::vector<PAYLOAD_RELEASE_CONFIG> bays;

    const std::vector<GPIO> pins = {
        mkPin(3,  OUTPUT,     0, 0,    "camera_flash"),
        mkPin(5,  OUTPUT,     0, 0,    "drop"),
        mkPin(12, PWM_OUTPUT, 50, 1000, "servo"),
        mkPin(21, INPUT,      0, 0,    "button"),
    };
    const Json_de pins_cfg = Json_de::array({
        {{"gpio", 3},  {"mode", 1}, {"name", "camera_flash"}},
        {{"gpio", 5},  {"mode", 1}, {"name", "drop"}, {"events", true}},
        {{"gpio", 12}, {"mode", 2}, {"value", 50}, {"width", 1000}, {"name", "servo"}},
        {{"gpio", 21}, {"mode", 0}, {"name", "button"}},
    });

    // parse first: only a configured payload.release reserves its pin
    const Json_de config = {
        {"pins", pins_cfg},
        {"payload_release", {{"name", "drop"}, {"release_value", 1}, {"rest_value", 0}}},
    };
    CHECK(payloadParseConfig(config, pins, bays, warnings, err) && bays.size() == 1,
          "release config parses: " + err);
    const std::set<std::string> reserved_pins = {bays[0].name};
    CHECK(gpioPinIsReserved(pins[1], reserved_pins)
          && !gpioPinIsReserved(pins[0], reserved_pins)
          && !gpioPinIsReserved(pins[1], {}),
          "gpioPinIsReserved matches only the named pin");

    warnings.clear();
    std::vector<PIN_SURFACE> surfaces =
        gpioBuildSurfaces(config.value("pins", Json_de::array()), pins,
                          reserved_pins, warnings);
    const PIN_SURFACE* drop = findByPin(surfaces, 5);
    CHECK(drop && drop->key.empty() && !drop->events,
          "reserved pin keeps its row but loses key and events");
    CHECK(findByKey(surfaces, "drop") == nullptr, "no surface key 'drop'");
    CHECK(warnings.size() == 1, "events:true on the reserved pin warns once, got "
          + std::to_string(warnings.size()));

    const PIN_SURFACE* flash = findByPin(surfaces, 3);
    CHECK(flash && flash->key == "camera_flash" && flash->events,
          "other pins unaffected");

    const Json_de advert = gpioBuildAdvert(pins, surfaces, reserved_pins, "1.6.4", warnings);
    CHECK(de::comm::capValidateAdvert(advert, err), "advert validates: " + err);
    CHECK(!advert["actions"].contains("drop"), "no gpio.drop action");
    CHECK(advert["actions"].contains("camera_flash"), "other per-pin actions stay");
    CHECK(!advert["state"].contains("drop"), "reserved pin out of gpio state");
    const std::string pin_desc = advert["actions"]["write"]["params"]["pin"]["desc"];
    CHECK(pin_desc.find("drop") == std::string::npos
          && pin_desc.find("camera_flash") != std::string::npos,
          "write/read pin desc omits the reserved pin: " + pin_desc);

    // a reserved PWM pin is stripped the same way; without an events
    // flag there is nothing to override and no warning
    {
        const Json_de config2 = {
            {"pins", pins_cfg},
            {"payload_release", {{"name", "servo"}, {"release_width", 102}, {"rest_width", 51}}},
        };
        CHECK(payloadParseConfig(config2, pins, bays, warnings, err)
              && bays.size() == 1 && bays[0].pwm,
              "pwm release config parses: " + err);
        warnings.clear();
        surfaces = gpioBuildSurfaces(config2.value("pins", Json_de::array()), pins,
                                     {bays[0].name}, warnings);
        const PIN_SURFACE* servo = findByPin(surfaces, 12);
        CHECK(servo && servo->key.empty() && !servo->events,
              "reserved PWM pin loses key and events too");
        CHECK(warnings.empty(), "no events flag -> silent strip, got "
              + std::to_string(warnings.size()));
        const PIN_SURFACE* drop_free = findByPin(surfaces, 5);
        CHECK(drop_free && drop_free->key == "drop" && drop_free->events,
              "drop keeps its surface when it is not the release pin");
    }

    // no configured release -> nothing is reserved
    {
        warnings.clear();
        surfaces = gpioBuildSurfaces(pins_cfg, pins, {}, warnings);
        CHECK(findByKey(surfaces, "drop") != nullptr && warnings.empty(),
              "no release -> drop keeps its surface without warnings");
    }

    // TASK-EV-PAY Part B: every bay pin is reserved, not just the first
    {
        const Json_de config3 = {
            {"pins", pins_cfg},
            {"payload_release", Json_de::array({
                {{"key", "main"},  {"name", "drop"},
                 {"release_value", 1}, {"rest_value", 0}},
                {{"key", "belly"}, {"name", "servo"},
                 {"release_width", 102}, {"rest_width", 51}},
            })},
        };
        CHECK(payloadParseConfig(config3, pins, bays, warnings, err)
              && bays.size() == 2, "two-bay release config parses: " + err);
        warnings.clear();
        surfaces = gpioBuildSurfaces(config3.value("pins", Json_de::array()),
                                     pins,
                                     {bays[0].name, bays[1].name}, warnings);
        CHECK(findByPin(surfaces, 5)->key.empty()
              && findByPin(surfaces, 12)->key.empty(),
              "both bay pins lose their surface keys");
        CHECK(findByPin(surfaces, 3)->key == "camera_flash",
              "unrelated pins keep their surfaces");
        const Json_de advert3 = gpioBuildAdvert(pins, surfaces,
                                                {bays[0].name, bays[1].name},
                                                "1.6.4", warnings);
        CHECK(!advert3["actions"].contains("drop")
              && !advert3["actions"].contains("servo")
              && advert3["actions"].contains("camera_flash"),
              "no gpio action for any bay pin");
        CHECK(!advert3["state"].contains("drop")
              && !advert3["state"].contains("servo"),
              "both bay pins out of gpio state");
    }
}

static void testDebounce ()
{
    // first sample returns BASELINE with stable set; it is stored
    // silently (seedGPIOByNumber), not an edge
    {
        DEBOUNCE d;
        CHECK(gpioDebounce(d, 1, 0, 50) == DEBOUNCE_BASELINE && d.stable == 1,
              "first sample returns BASELINE with stable set");
        CHECK(gpioDebounce(d, 1, 10, 50) == DEBOUNCE_NONE, "same level stays silent");

        DEBOUNCE d2;
        CHECK(gpioDebounce(d2, 0, 0, 50) == DEBOUNCE_BASELINE && d2.stable == 0,
              "baseline low is seeded too");
    }

    // a bounce shorter than debounce_ms is ignored; a hold produces
    // exactly one edge
    {
        DEBOUNCE d;
        gpioDebounce(d, 0, 0, 50);              // baseline low
        CHECK(gpioDebounce(d, 1, 10, 50) == DEBOUNCE_NONE, "candidate not stable yet");
        CHECK(gpioDebounce(d, 0, 20, 50) == DEBOUNCE_NONE, "bounce back resets the candidate");
        CHECK(gpioDebounce(d, 1, 30, 50) == DEBOUNCE_NONE, "new candidate restarts the timer");
        CHECK(gpioDebounce(d, 1, 70, 50) == DEBOUNCE_NONE, "still inside 50 ms");
        CHECK(gpioDebounce(d, 1, 80, 50) == DEBOUNCE_EDGE, "held >= 50 ms -> one edge");
        CHECK(gpioDebounce(d, 1, 90, 50) == DEBOUNCE_NONE, "no second edge");
        CHECK(gpioDebounce(d, 1, 200, 50) == DEBOUNCE_NONE, "stable stays silent");

        // edge back down after another hold
        CHECK(gpioDebounce(d, 0, 210, 50) == DEBOUNCE_NONE, "low candidate starts");
        CHECK(gpioDebounce(d, 0, 260, 50) == DEBOUNCE_EDGE, "low held -> edge back");
    }

    // debounce_ms = 0 gives an immediate edge
    {
        DEBOUNCE d;
        gpioDebounce(d, 0, 0, 0);
        CHECK(gpioDebounce(d, 1, 1, 0) == DEBOUNCE_EDGE, "zero debounce -> immediate edge");
    }
}

static void testPulseRestore ()
{
    // GF-04: a pulse restores only when the pin generation is untouched;
    // any non-pulse write - even a same-level no-op - bumps it
    CHECK(gpioPulseShouldRestore(3, 3), "equal generations -> restore");
    CHECK(!gpioPulseShouldRestore(3, 4), "bumped generation -> no restore");
}

static void testWellKnownNames ()
{
    // AN-0117 registry: a write to a SYSTEM pin emits no 6520 status
    // event; a GENERIC pin emits only on a real change.
    const GPIO power = mkPin(2, OUTPUT, 0, 0, "power_led", SYSTEM);
    CHECK(!gpioWriteTriggersStatusEvent(power, 1, 0), "SYSTEM digital write emits nothing");
    const GPIO led = mkPin(4, PWM_OUTPUT, 100, 500, "connection_led", SYSTEM);
    CHECK(!gpioWriteTriggersStatusEvent(led, 100, 700), "SYSTEM PWM write emits nothing");
    const GPIO flash = mkPin(3, OUTPUT, 0, 0, "camera_flash");
    CHECK(gpioWriteTriggersStatusEvent(flash, 1, 0), "GENERIC changed write emits");
    CHECK(!gpioWriteTriggersStatusEvent(flash, 0, 0), "GENERIC same-level write stays silent");
    const GPIO strobe = mkPin(18, PWM_OUTPUT, 100, 500, "flash_strobe");
    CHECK(gpioWriteTriggersStatusEvent(strobe, 100, 700), "GENERIC PWM width change emits");
    CHECK(!gpioWriteTriggersStatusEvent(strobe, 100, 500), "GENERIC PWM same width stays silent");

    // config names are accepted in any case and stored lowercase.
    CHECK(gpioNormalizePinName("CAMERA_FLASH") == "camera_flash", "uppercase config name loads lowercase");
    CHECK(gpioNormalizePinName("Flash_Strobe") == "flash_strobe", "mixed case normalized");
    CHECK(gpioNormalizePinName("camera_flash") == "camera_flash", "lowercase unchanged");
    CHECK(gpioNormalizePinName("").empty(), "empty stays empty");
}

/**
 * @brief GL-0257: mic_led and camera_led are well-known SYSTEM names in
 * the AN-0117 registry - on while the microphone / video stream is live,
 * driven by the module that owns the stream, never by an operator. A
 * config that names pins "MIC_LED" / "CAMERA_LED" loads them lowercase
 * with no error, and a write to either sends no GPIO_STATUS event.
 */
static void testStreamLedNames ()
{
    // the pins[] entries a board config carries; the pin number is
    // board-dependent, so only the names and gpio_type are fixed
    const Json_de cfg = Json_de::array({
        {{"gpio", 4},  {"mode", 1}, {"value", 0}, {"gpio_type", 1}, {"name", "MIC_LED"}},
        {{"gpio", 17}, {"mode", 1}, {"value", 0}, {"gpio_type", 1}, {"name", "CAMERA_LED"}},
    });

    // the same name handling initGPIOFromConfigFile applies to "name"
    const std::vector<GPIO> pins = {
        mkPin(4,  OUTPUT, 0, 0,
              gpioNormalizePinName(cfg[0]["name"].get<std::string>()), SYSTEM),
        mkPin(17, OUTPUT, 0, 0,
              gpioNormalizePinName(cfg[1]["name"].get<std::string>()), SYSTEM),
    };
    CHECK(pins[0].pin_name == "mic_led" && pins[0].gpio_type == SYSTEM,
          "config 'MIC_LED' loads as SYSTEM pin 'mic_led'");
    CHECK(pins[1].pin_name == "camera_led" && pins[1].gpio_type == SYSTEM,
          "config 'CAMERA_LED' loads as SYSTEM pin 'camera_led'");

    std::vector<std::string> warnings;
    const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, {}, warnings);
    CHECK(warnings.empty(), "stream-LED config loads with no warnings, got "
          + std::to_string(warnings.size()));
    const PIN_SURFACE* mic = findByKey(surfaces, "mic_led");
    const PIN_SURFACE* cam = findByKey(surfaces, "camera_led");
    CHECK(mic && mic->pin_number == 4 && !mic->events,
          "mic_led surfaces under its key, events off");
    CHECK(cam && cam->pin_number == 17 && !cam->events,
          "camera_led surfaces under its key, events off");

    // a real-change write to either SYSTEM pin sends no GPIO_STATUS
    CHECK(!gpioWriteTriggersStatusEvent(pins[0], 1, 0),
          "write to mic_led sends no GPIO_STATUS event");
    CHECK(!gpioWriteTriggersStatusEvent(pins[1], 1, 0),
          "write to camera_led sends no GPIO_STATUS event");
    const GPIO generic = mkPin(3, OUTPUT, 0, 0, "camera_flash");
    CHECK(gpioWriteTriggersStatusEvent(generic, 1, 0),
          "GENERIC write still sends GPIO_STATUS");
}

int main ()
{
    testBuildSurfaces();
    testLogicalAndRaw();
    testParseEventName();
    testEdgeEvents();
    testNonceRing();
    testDedupeKey();
    testPlanCommand();
    testPwmFreq();
    testPinActionsAdvert();
    testAdvertEventPatterns();
    testReservedReleasePin();
    testDebounce();
    testPulseRestore();
    testWellKnownNames();
    testStreamLedNames();

    if (failures == 0) std::cout << "test_gpio_events: all passed" << std::endl;
    return failures == 0 ? 0 : 1;
}
