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
    const Json_de advert = gpioBuildAdvert(samplePins(), {}, "", "1.6.4", warnings);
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

    // no pins -> still a valid advert (actions only)
    const Json_de empty = gpioBuildAdvert({}, {}, "", "1.6.4", warnings);
    CHECK(capValidateAdvert(empty, err), "empty-pins advert must validate: " + err);
    CHECK(!empty.contains("state"), "no state without output pins");
}

static void testPayloadConfig ()
{
    std::vector<GPIO> pins = samplePins();
    pins.push_back(mkPin(12, PWM_OUTPUT, 50, 1000, "drop_servo"));
    pins.push_back(mkPin(5, OUTPUT, 0, 0, "drop_relay"));
    PAYLOAD_RELEASE_CONFIG cfg;
    std::string err;

    CHECK(payloadParseConfig(Json_de::object(), pins, cfg, err) && !cfg.enabled, "absent block -> disabled, ok");

    Json_de c = {{"payload_release", {{"name", "drop_relay"}, {"release_value", 1}, {"rest_value", 0}, {"pulse_ms", 800}}}};
    CHECK(payloadParseConfig(c, pins, cfg, err) && cfg.enabled, "digital config: " + err);
    CHECK(!cfg.pwm && cfg.pin_number == 5 && cfg.release == 1 && cfg.rest == 0 && cfg.pulse_ms == 800, "digital fields");

    c = {{"payload_release", {{"name", "drop_servo"}, {"release_width", 102}, {"rest_width", 51}}}};
    CHECK(payloadParseConfig(c, pins, cfg, err) && cfg.enabled, "pwm config: " + err);
    CHECK(cfg.pwm && cfg.pin_number == 12 && cfg.release == 102 && cfg.rest == 51 && cfg.pwm_freq == 50, "pwm fields");
    CHECK(cfg.pulse_ms == 1500, "default pulse 1500 ms");

    // microsecond widths would be clamped to 100% duty by writePWM
    c = {{"payload_release", {{"name", "drop_servo"}, {"release_width", 2000}, {"rest_width", 1000}}}};
    CHECK(!payloadParseConfig(c, pins, cfg, err) && !cfg.enabled, "widths above 1024 rejected");

    c = {{"payload_release", {{"name", "drop_servo"}, {"release_value", 1}, {"rest_value", 0}}}};
    CHECK(!payloadParseConfig(c, pins, cfg, err) && !cfg.enabled, "pwm pin needs widths");
    c = {{"payload_release", {{"name", "nope"}, {"release_value", 1}, {"rest_value", 0}}}};
    CHECK(!payloadParseConfig(c, pins, cfg, err), "unknown pin rejected");
    c = {{"payload_release", {{"name", "button"}, {"release_value", 1}, {"rest_value", 0}}}};
    CHECK(!payloadParseConfig(c, pins, cfg, err), "input pin rejected");
    c = {{"payload_release", {{"name", "drop_relay"}, {"release_value", 1}, {"rest_value", 0}, {"pulse_ms", 6000}}}};
    CHECK(!payloadParseConfig(c, pins, cfg, err), "pulse longer than timeout rejected");

    c = {{"payload_release", {{"name", "drop_relay"}, {"release_value", 1}, {"rest_value", 0}}}};
    payloadParseConfig(c, pins, cfg, err);
    const Json_de advert = payloadBuildAdvert(cfg, "1.6.4");
    CHECK(capValidateAdvert(advert, err), "payload advert must validate: " + err);
    CHECK(advert["ns"] == "payload" && advert["actions"].contains("release"), "payload.release advertised");
    CHECK(advert["actions"]["release"]["timeout_s"] == 5, "release timeout_s 5");
    CHECK(advert["events"].contains("released"), "payload.released event");
    CHECK(paramErrors(advert, "release", Json_de::object()) == 0, "release takes no params");
}

static void testReleaseSequence ()
{
    PAYLOAD_RELEASE_CONFIG cfg;
    cfg.enabled = true; cfg.release = 2000; cfg.rest = 1000; cfg.pulse_ms = 120; cfg.pwm = true;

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
    testReleaseSequence();

    if (failures == 0) std::cout << "test_gpio_caps: all passed" << std::endl;
    return failures == 0 ? 0 : 1;
}
