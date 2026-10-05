/**
 * @file test_gpio_events.cpp
 * @brief GPIO-Events megaplan: pin surface model (keys, gating, polarity),
 *        gpio.<key>.<verb> name parsing, edge rules, command planning,
 *        nonce dedupe and input debounce. Pure logic, no WiringPi, no bus.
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
        const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, warnings);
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
              && pwm->on_width == 1000, "PWM key fallback + on_width from width");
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
        const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, warnings);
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
        const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, warnings);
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
        const std::vector<PIN_SURFACE> surfaces = gpioBuildSurfaces(cfg, pins, warnings);
        const PIN_SURFACE* led = findByPin(surfaces, 3);
        const PIN_SURFACE* btn = findByPin(surfaces, 4);
        CHECK(led && btn, "bad options never drop a pin");
        CHECK(led && led->events && !led->active_low && led->pulse_ms == 500 && led->on_width == 0,
              "bad options fall back to defaults");
        CHECK(btn && btn->debounce_ms == 50, "bad debounce falls back");
        CHECK(warnings.size() == 5, "each bad option warns, got " + std::to_string(warnings.size()));
    }
}

static void testLogicalAndRaw ()
{
    PIN_SURFACE s;
    s.pin_number = 3; s.key = "led"; s.events = true;
    s.active_low = false; s.on_width = 0;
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
                              bool active_low = false, uint on_width = 0)
{
    PIN_SURFACE s;
    s.pin_number = pin; s.kind = kind; s.key = key;
    s.events = true; s.active_low = active_low; s.on_width = on_width;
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

int main ()
{
    testBuildSurfaces();
    testLogicalAndRaw();
    testParseEventName();
    testEdgeEvents();
    testNonceRing();

    if (failures == 0) std::cout << "test_gpio_events: all passed" << std::endl;
    return failures == 0 ? 0 : 1;
}
