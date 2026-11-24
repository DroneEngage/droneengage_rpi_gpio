/**
 * @file test_gpio_sim.cpp
 * @brief GL-0212: the sim target writes one payload_drop truth row for
 *        each payload release. Built with -DDE_SIM_BUILD=1 and
 *        TEST_MODE_NO_WIRINGPI_LINK: no WiringPi, no bus. A release is a
 *        CAUSE_RELEASE pulse (release level, rest level) through the real
 *        CGPIODriver; the sim observer reads the unit position from a
 *        9102-style location message.
 */

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unistd.h>
#include <vector>

#include "../gpio_driver.hpp"
#include "../gpio_sim.hpp"

using namespace de::gpio;

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::cerr << "FAIL: " << msg << std::endl; ++failures; } } while(0)

static std::vector<Json_de> readRows (const std::string& path)
{
    std::vector<Json_de> rows;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line))
    {
        if (!line.empty()) rows.push_back(Json_de::parse(line));
    }
    return rows;
}

int main ()
{
    const std::string dir = std::filesystem::temp_directory_path() /
                            ("gpio_sim_" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    const std::string truth = dir + "/truth.jsonl";

    CGPIOSim& sim = CGPIOSim::getInstance();
    CHECK(sim.initTruth(truth, "u1"), "truth writer opens");

    CGPIODriver& driver = CGPIODriver::getInstance();
    GPIO pin;
    pin.pin_number = 17; pin.pin_mode = OUTPUT; pin.pin_value = 0;
    pin.pin_pwm_width = 0; pin.pin_name = "drop_left";
    driver.configurePort(pin);
    driver.setChangeObserver([&sim](const PIN_CHANGE& c) { sim.onPinChange(c); });

    // no unit position yet: a release writes no row (same as the stub)
    driver.writePin(17, 1, CAUSE_RELEASE);
    driver.writePin(17, 0, CAUSE_RELEASE);
    CHECK(readRows(truth).empty(), "no position -> no row");

    // 9102 location: la/ln in 1e-7 deg, r in mm
    sim.onLocation({{"la", 300456789}, {"ln", -97123456}, {"a", 584000}, {"r", 12500}});

    // one release = one row (release write + rest write)
    driver.writePin(17, 1, CAUSE_RELEASE);
    driver.writePin(17, 0, CAUSE_RELEASE);
    std::vector<Json_de> rows = readRows(truth);
    CHECK(rows.size() == 1, "one release -> one truth row, got " + std::to_string(rows.size()));
    if (rows.size() == 1)
    {
        const Json_de& r = rows[0];
        CHECK(r.value("type", "") == "detection", "type detection");
        CHECK(r.value("src", "") == "payload", "src payload");
        CHECK(r.value("unit", "") == "u1", "unit");
        CHECK(r.value("tid", "") == "payload", "tid payload");
        CHECK(r.value("cls", "") == "payload_drop", "cls payload_drop");
        CHECK(r.value("sent", false) == true, "sent true");
        CHECK(r.contains("t_ms") && r["t_ms"].is_number(), "t_ms");
        CHECK(r.contains("lat") && r["lat"].get<double>() > 30.0456 && r["lat"].get<double>() < 30.0457, "lat");
        CHECK(r.contains("lng") && r["lng"].get<double>() < -9.7123 && r["lng"].get<double>() > -9.7124, "lng");
        CHECK(r.contains("alt_m") && r["alt_m"].get<double>() == 12.5, "alt_m");
    }

    // a second release writes a second row
    driver.writePin(17, 1, CAUSE_RELEASE);
    driver.writePin(17, 0, CAUSE_RELEASE);
    CHECK(readRows(truth).size() == 2, "second release -> second row");

    // a GPIO write with cause CAUSE_EVENT writes no row
    driver.writePin(17, 1, CAUSE_EVENT);
    driver.writePin(17, 0, CAUSE_EVENT);
    driver.writePin(17, 1, CAUSE_INVOKE);
    driver.writePin(17, 0, CAUSE_INVOKE);
    CHECK(readRows(truth).size() == 2, "CAUSE_EVENT / CAUSE_INVOKE write no row");

    std::filesystem::remove_all(dir);
    if (failures) { std::cerr << failures << " failure(s)" << std::endl; return 1; }
    std::cout << "PASS test_gpio_sim" << std::endl;
    return 0;
}
