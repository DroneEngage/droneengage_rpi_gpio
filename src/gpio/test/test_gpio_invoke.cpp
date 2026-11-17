/**
 * @file test_gpio_invoke.cpp
 * @brief DE-0204/DE-0182: drive the real CGPIOMain::onCapabilityInvoke
 *        across a simulated module restart. The persisted actuation
 *        cache (D16, MP-0443) must replay the stored result so the pin
 *        actuates once, not twice. TEST_MODE_NO_WIRINGPI_LINK build:
 *        no WiringPi, no bus - the driver's pin values stay in memory.
 */

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unistd.h>

#include "../de_common/de_databus/configFile.hpp"
#include "../gpio_main.hpp"
#include "../gpio_driver.hpp"
#include "../gpio_caps.hpp"

using namespace de::gpio;

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::cerr << "FAIL: " << msg << std::endl; ++failures; } } while(0)

static uint readPinValue (const uint pin_number)
{
    GPIO gpio;
    if (!CGPIODriver::getInstance().getGPIOCopyByNumber(pin_number, gpio)) return UINT32_MAX;
    return gpio.pin_value;
}

int main ()
{
    const std::string dir = std::filesystem::temp_directory_path() /
                            ("gpio_invoke_" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    const std::string cfg_path = dir + "/de_rpi_gpio.config.module.json";
    const std::string cache_path = dir + "/de_gpio_invoke_cache.json";

    // one digital output on pin 23
    {
        std::ofstream cfg(cfg_path);
        cfg << R"({"pins":[{"gpio":23,"mode":1,"name":"led"}]})";
    }
    de::CConfigFile::getInstance().initConfigFile(cfg_path.c_str());
    CHECK(CGPIODriver::getInstance().init(), "driver loads the test config");
    CHECK(readPinValue(23) == 0, "pin starts low");

    CGPIOMain& gpio_main = CGPIOMain::getInstance();
    // boot: setupCapabilities loads the persisted actuation cache
    gpio_main.testReloadActuationCache(cache_path);

    const Json_de params = {{GPIO_CAP_PIN, 23}, {GPIO_CAP_VALUE, 1}};
    std::string err;
    const Json_de first = gpio_main.onCapabilityInvoke("inv:1", GPIO_CAP_NS,
                                                       GPIO_CAP_ACTION_WRITE, params, err);
    CHECK(err.empty(), "first invoke succeeds");
    CHECK(readPinValue(23) == 1, "first invoke drives the pin");

    // the pin drifts back to 0 - a restart drops the line; if the
    // replayed invoke actuated a second time the test would see 1 again
    CGPIODriver::getInstance().writePin(23, 0);
    CHECK(readPinValue(23) == 0, "pin reset before the restart");

    // module restart: a fresh cache loads the same file
    gpio_main.testReloadActuationCache(cache_path);

    err.clear();
    const Json_de replayed = gpio_main.onCapabilityInvoke("inv:1", GPIO_CAP_NS,
                                                          GPIO_CAP_ACTION_WRITE, params, err);
    CHECK(err.empty(), "post-restart resend still succeeds");
    CHECK(replayed == first, "resend returns the persisted result");
    CHECK(readPinValue(23) == 0,
          "post-restart resend replays instead of actuating a second time");

    // a different invoke id still actuates after the restart
    err.clear();
    gpio_main.onCapabilityInvoke("inv:2", GPIO_CAP_NS,
                                 GPIO_CAP_ACTION_WRITE, params, err);
    CHECK(err.empty(), "a new invoke id succeeds");
    CHECK(readPinValue(23) == 1, "a new invoke id actuates");

    std::filesystem::remove_all(dir);

    if (failures == 0) { std::cout << "PASS test_gpio_invoke" << std::endl; return 0; }
    std::cerr << failures << " failure(s)" << std::endl;
    return 1;
}
