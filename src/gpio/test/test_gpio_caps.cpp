/**
 * @file test_gpio_caps.cpp
 * @brief TASK-P3-05: gpio advert from config, payload_release config
 *        parsing + advert, release pulse order and timing (fake driver).
 */

#include <chrono>
#include <iostream>
#include <vector>

#include "../gpio_caps.hpp"
#include "../gpio_events.hpp"
#include "de_databus/cap_schema.hpp"

using namespace de::gpio;
using de::comm::capValidateAdvert;
using de::comm::capCheckParams;
using de::comm::capFindAction;

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::cerr << "FAIL: " << msg << std::endl; ++failures; } } while(0)

static GPIO mkPin (uint n, uint mode, uint value, uint width, const std::string& name)
{
    GPIO g;
    g.pin_number = n; g.pin_mode = mode; g.pin_value = value;
    g.pin_pwm_width = width; g.gpio_type = GENERIC; g.pin_name = name;
    return g;
}

// the shipped de_rpi_gpio.config.module.json pins + one input and a
// name that is not a valid capability key
static std::vector<GPIO> samplePins ()
{
    return {
        mkPin(2, OUTPUT, 1, 0, "power_led"),
        mkPin(3, OUTPUT, 1, 0, "camera_flash"),
        mkPin(18, PWM_OUTPUT, 100, 1000, ""),
        mkPin(21, INPUT, 0, 0, "button"),
        mkPin(22, OUTPUT, 0, 0, "Drop-Servo"),
    };
}

static size_t paramErrors (const Json_de& advert, const std::string& act, const Json_de& with)
{
    const Json_de* a = capFindAction(advert, act);
    if (a == nullptr) return 99;
    Json_de filled;
    return capCheckParams(a->value("params", Json_de::object()), with, filled).size();
}

static void testGpioAdvert ()
{
    std::vector<std::string> warnings;
    const Json_de advert = gpioBuildAdvert(samplePins(), {}, {}, "1.6.4", warnings);
    std::string err;
    CHECK(capValidateAdvert(advert, err), "gpio advert must validate: " + err);
    CHECK(advert["ns"] == "gpio", "ns gpio");

    const std::string desc = advert["actions"]["write"]["params"]["pin"]["desc"];
    CHECK(desc.find("power_led") != std::string::npos && desc.find("camera_flash") != std::string::npos,
          "pin desc lists the configured names: " + desc);

    // keep the Phase-2 wire names: pin/value/pwm
    CHECK(paramErrors(advert, "write", {{"pin", "camera_flash"}, {"value", 1}}) == 0, "write by name");
    CHECK(paramErrors(advert, "write", {{"pin", 3}, {"value", 0}}) == 0, "write by number");
    CHECK(paramErrors(advert, "write", {{"pin", 18}, {"value", 50}, {"pwm", 512}}) == 0, "write pwm");
    CHECK(paramErrors(advert, "write", {{"pin", true}, {"value", 1}}) > 0, "pin bool rejected");
    CHECK(paramErrors(advert, "write", {{"pin", 3}}) > 0, "value required");
    CHECK(paramErrors(advert, "write", {{"pin", 18}, {"value", 50}, {"pwm", 2000}}) > 0, "pwm above 1024 rejected");
    CHECK(paramErrors(advert, "write", {{"name", "x"}, {"value", 1}}) > 0, "unknown key 'name' rejected");
    CHECK(paramErrors(advert, "read", {{"pin", "button"}}) == 0, "read by name");

    // state: output pins and, since GE-02, input pins too; invalid names
    // fall back to gpio_<n>
    const Json_de& st = advert["state"];
    CHECK(st.contains("power_led") && st.contains("camera_flash"), "named outputs in state");
    CHECK(st.contains("gpio_18"), "unnamed PWM pin -> gpio_18");
    CHECK(st.contains("gpio_22"), "invalid name -> gpio_22");
    CHECK(st.contains("button") && st["button"]["desc"].get<std::string>().find("input level") != std::string::npos,
          "inputs in state since GE-02");

    CHECK(gpioStateValue(samplePins()[2]) == 1000, "PWM state value is the width");
    CHECK(gpioStateValue(samplePins()[0]) == 1, "output state value is the level");

    // PF-02: event_patterns are advertised even on the surface-less
    // fallback advert (they describe the verb vocabulary); "resources"
    // only exists when a pin has an event surface
    CHECK(advert.contains("event_patterns")
          && advert["event_patterns"].contains("*.went_on")
          && advert["event_patterns"]["*.went_on"]["kind"] == "fact",
          "event_patterns advertised on the base advert");
    CHECK(advert["event_patterns"]["*.on"]["kind"] == "command",
          "command patterns marked kind:command");
    CHECK(!advert.contains("resources"), "no resources without surfaces");
    CHECK(advert["desc"].get<std::string>().find("gpio.<pin>.went_on") != std::string::npos,
          "desc keeps the pattern text for older GCSes");

    // no pins -> still a valid advert (actions only)
    const Json_de empty = gpioBuildAdvert({}, {}, {}, "1.6.4", warnings);
    CHECK(capValidateAdvert(empty, err), "empty-pins advert must validate: " + err);
    CHECK(!empty.contains("state"), "no state without output pins");
    CHECK(!empty.contains("resources"), "no resources without pins");
}

static void testPayloadConfig ()
{
    std::vector<GPIO> pins = samplePins();
    pins.push_back(mkPin(12, PWM_OUTPUT, 50, 1000, "drop_servo"));
    pins.push_back(mkPin(5, OUTPUT, 0, 0, "drop_relay"));
    std::vector<PAYLOAD_RELEASE_CONFIG> bays;
    std::vector<std::string> warnings;
    std::string err;

    CHECK(payloadParseConfig(Json_de::object(), pins, bays, warnings, err)
          && bays.empty(), "absent block -> disabled, ok");

    Json_de c = {{"payload_release", {{"name", "drop_relay"}, {"release_value", 1}, {"rest_value", 0}, {"pulse_ms", 800}}}};
    CHECK(payloadParseConfig(c, pins, bays, warnings, err) && bays.size() == 1,
          "digital config: " + err);
    CHECK(bays[0].key == "main" && !bays[0].pwm && bays[0].pin_number == 5
          && bays[0].release == 1 && bays[0].rest == 0 && bays[0].pulse_ms == 800,
          "digital fields, default bay key 'main'");

    c = {{"payload_release", {{"name", "drop_servo"}, {"release_width", 102}, {"rest_width", 51}}}};
    CHECK(payloadParseConfig(c, pins, bays, warnings, err) && bays.size() == 1,
          "pwm config: " + err);
    CHECK(bays[0].pwm && bays[0].pin_number == 12 && bays[0].release == 102
          && bays[0].rest == 51 && bays[0].pwm_freq == 50, "pwm fields");
    CHECK(bays[0].pulse_ms == 1500, "default pulse 1500 ms");

    // microsecond widths would be clamped to 100% duty by writePWM
    c = {{"payload_release", {{"name", "drop_servo"}, {"release_width", 2000}, {"rest_width", 1000}}}};
    CHECK(!payloadParseConfig(c, pins, bays, warnings, err) && bays.empty(),
          "widths above 1024 rejected");

    c = {{"payload_release", {{"name", "drop_servo"}, {"release_value", 1}, {"rest_value", 0}}}};
    CHECK(!payloadParseConfig(c, pins, bays, warnings, err), "pwm pin needs widths");
    c = {{"payload_release", {{"name", "nope"}, {"release_value", 1}, {"rest_value", 0}}}};
    CHECK(!payloadParseConfig(c, pins, bays, warnings, err), "unknown pin rejected");
    c = {{"payload_release", {{"name", "button"}, {"release_value", 1}, {"rest_value", 0}}}};
    CHECK(!payloadParseConfig(c, pins, bays, warnings, err), "input pin rejected");
    c = {{"payload_release", {{"name", "drop_relay"}, {"release_value", 1}, {"rest_value", 0}, {"pulse_ms", 6000}}}};
    CHECK(!payloadParseConfig(c, pins, bays, warnings, err), "pulse longer than timeout rejected");

    c = {{"payload_release", {{"name", "drop_relay"}, {"release_value", 1}, {"rest_value", 0}}}};
    payloadParseConfig(c, pins, bays, warnings, err);
    const Json_de advert = payloadBuildAdvert(bays, "1.6.4");
    CHECK(capValidateAdvert(advert, err), "payload advert must validate: " + err);
    CHECK(advert["ns"] == "payload" && advert["actions"].contains("release"), "payload.release advertised");
    CHECK(advert["actions"]["release"]["timeout_s"] == 5, "release timeout_s 5");
    CHECK(advert["events"].contains("released"), "payload.released event");
    // frozen fields byte-identical; EV-PAY adds payload.main + optional bay
    CHECK(advert["events"]["released"]["payload"]["t"]
          == Json_de({{"type", "number"}, {"desc", "unix time, seconds"}}),
          "released.payload.t byte-identical");
    CHECK(advert["actions"].contains("main"), "payload.main action");
    CHECK(paramErrors(advert, "release", Json_de::object()) == 0, "release with no params ok");
    CHECK(paramErrors(advert, "release", {{"bay", "main"}}) == 0, "release bay=main ok");
    CHECK(paramErrors(advert, "release", {{"bay", "nope"}}) > 0, "unknown bay rejected");
    CHECK(advert["events"]["released"]["payload"]["bay"]["optional"] == true,
          "released gains optional bay");
    CHECK(advert["desc"].get<std::string>().find("payload.<bay>.released")
          != std::string::npos, "desc names the per-bay fact");
}


/**
 * @brief TASK-EV-PAY Part B: the array form of "payload_release" gives
 * several bays, each a payload.<key> action on its own (reserved) pin.
 */
static void testPayloadBays ()
{
    std::vector<GPIO> pins = samplePins();
    pins.push_back(mkPin(5, OUTPUT, 0, 0, "drop_left"));
    pins.push_back(mkPin(6, OUTPUT, 0, 0, "drop_right"));
    std::vector<PAYLOAD_RELEASE_CONFIG> bays;
    std::vector<std::string> warnings;
    std::string err;

    // two bays, each needs a key
    Json_de c = {{"payload_release", Json_de::array({
        {{"key", "left"},  {"name", "drop_left"},  {"release_value", 1}, {"rest_value", 0}},
        {{"key", "right"}, {"name", "drop_right"}, {"release_value", 1}, {"rest_value", 0},
         {"pulse_ms", 500}},
    })}};
    CHECK(payloadParseConfig(c, pins, bays, warnings, err) && bays.size() == 2,
          "two bays: " + err);
    CHECK(bays[0].key == "left" && bays[0].pin_number == 5
          && bays[1].key == "right" && bays[1].pin_number == 6
          && bays[1].pulse_ms == 500, "bay fields");

    const Json_de advert = payloadBuildAdvert(bays, "1.6.4");
    CHECK(capValidateAdvert(advert, err), "two-bay advert validates: " + err);
    CHECK(advert["actions"].contains("left") && advert["actions"].contains("right"),
          "payload.left / payload.right actions");
    CHECK(advert["actions"]["release"]["params"]["bay"]["values"]
          == Json_de::array({"left", "right"}), "bay enum lists both keys");
    CHECK(advert["actions"]["release"]["params"]["bay"]["default"] == "left",
          "bay default is the first bay");

    // key problems skip the bay with a warning; pin problems stay fatal
    warnings.clear();
    c = {{"payload_release", Json_de::array({
        {{"key", "release"}, {"name", "drop_left"},  {"release_value", 1}, {"rest_value", 0}},
        {{"key", "Left"},    {"name", "drop_left"},  {"release_value", 1}, {"rest_value", 0}},
        {{"key", "left"},    {"name", "drop_left"},  {"release_value", 1}, {"rest_value", 0}},
        {{"key", "left"},    {"name", "drop_right"}, {"release_value", 1}, {"rest_value", 0}},
        {{"name", "drop_right"},                     {"release_value", 1}, {"rest_value", 0}},
        {{"key", "right"},   {"name", "drop_right"}, {"release_value", 1}, {"rest_value", 0}},
    })}};
    CHECK(payloadParseConfig(c, pins, bays, warnings, err) && bays.size() == 2
          && bays[0].key == "left" && bays[1].key == "right",
          "bad/reserved/duplicate keys skipped");
    CHECK(warnings.size() == 4, "each skipped bay warns once, got "
          + std::to_string(warnings.size()));

    // an object with an explicit key names the single bay
    c = {{"payload_release", {{"key", "belly"}, {"name", "drop_left"},
                              {"release_value", 1}, {"rest_value", 0}}}};
    CHECK(payloadParseConfig(c, pins, bays, warnings, err) && bays.size() == 1
          && bays[0].key == "belly", "object form takes an optional key");

    // a bad pin inside the array is still fatal (unknown pin name)
    c = {{"payload_release", Json_de::array({
        {{"key", "left"}, {"name", "nope"}, {"release_value", 1}, {"rest_value", 0}},
    })}};
    CHECK(!payloadParseConfig(c, pins, bays, warnings, err), "bad pin in array is fatal");
}

static void testReleaseSequence ()
{
    PAYLOAD_RELEASE_CONFIG cfg;
    cfg.release = 2000; cfg.rest = 1000; cfg.pulse_ms = 120; cfg.pwm = true;

    // fake driver: record writes with their time
    std::vector<std::pair<uint, double>> writes;
    const auto t0 = std::chrono::steady_clock::now();
    auto ms_since = [&t0]() {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    };

    payloadRunRelease(cfg, [&](uint v) { writes.push_back({v, ms_since()}); });

    CHECK(writes.size() == 2, "two writes (release, rest)");
    if (writes.size() == 2)
    {
        CHECK(writes[0].first == 2000 && writes[1].first == 1000, "release then rest");
        const double held = writes[1].second - writes[0].second;
        CHECK(held >= 120.0 && held < 400.0, "held for pulse_ms, got " + std::to_string(held) + " ms");
    }

    // injected sleep sees exactly pulse_ms
    uint slept = 0;
    writes.clear();
    payloadRunRelease(cfg, [&](uint v) { writes.push_back({v, 0}); }, [&](uint ms) { slept = ms; });
    CHECK(slept == 120 && writes.size() == 2, "sleep called with pulse_ms");
}

int main ()
{
    testGpioAdvert();
    testPayloadConfig();
    testPayloadBays();
    testReleaseSequence();

    if (failures == 0) std::cout << "test_gpio_caps: all passed" << std::endl;
    return failures == 0 ? 0 : 1;
}
