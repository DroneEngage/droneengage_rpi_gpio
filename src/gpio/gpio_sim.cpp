/**
 * @brief GL-0211: the sim GPIO driver - the GE-05 test-mode input seam,
 *        moved verbatim out of gpio_driver.cpp. "gpio_inputs.json" in
 *        the working directory ({"<pin number>": 0|1}) drives the
 *        simulated input levels; the file is re-read when its inode,
 *        size or mtime changes - atomic replacement swaps the inode even
 *        when the timestamps collide - checked at most every 100 ms. A
 *        missing file reads 0 (the previous behaviour).
 *
 * Compiles into de_rpi_gpio_sim and the gpio unit tests only; the
 * production target never links this file.
 */

#include <chrono>
#include <fstream>
#include <map>
#include <sys/stat.h>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "gpio_sim.hpp"

#if DE_SIM_BUILD
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_sim/de_sim_context.hpp"
#include "../de_common/de_sim/de_truth_writer.hpp"
#endif

using namespace de::gpio;

namespace {
    /// GL-0211: self-register under "sim" - a TEST_MODE_NO_WIRINGPI_LINK
    /// unit-test binary has no entry point to register drivers, so the
    /// driver's init() finds "sim" as the only registered name. The
    /// production target never links this file.
    [[maybe_unused]] const bool gpio_sim_driver_registered =
        de::gpio::CGpioHwFactory::add("sim",
            []() -> de::gpio::CGpioHw* { return &de::gpio::CGPIOSim::getInstance(); });
}


/**
 * @brief GE-05 test-mode input seam: "gpio_inputs.json" in the working
 * directory ({"<pin number>": 0|1}) drives the simulated input levels.
 * Re-read when the file's inode, size or mtime changes - atomic
 * replacement swaps the inode even when the timestamps collide -
 * checked at most every 100 ms. A missing file reads 0 (the previous
 * behaviour).
 */
static int testModeReadInput (const uint pin_number)
{
    static std::map<uint,int> injected_inputs;
    static ino_t  inputs_ino = 0;
    static off_t  inputs_size = -1;
    static time_t inputs_mtime_sec = 0;
    static long   inputs_mtime_nsec = 0;
    static uint64_t inputs_checked_ms = 0;

    const uint64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (now_ms - inputs_checked_ms >= 100)
    {
        inputs_checked_ms = now_ms;

        struct stat file_stat;
        if (stat("gpio_inputs.json", &file_stat) == 0)
        {
            if (file_stat.st_ino != inputs_ino
                || file_stat.st_size != inputs_size
                || file_stat.st_mtime != inputs_mtime_sec
                || file_stat.st_mtim.tv_nsec != inputs_mtime_nsec)
            {
                inputs_ino        = file_stat.st_ino;
                inputs_size       = file_stat.st_size;
                inputs_mtime_sec  = file_stat.st_mtime;
                inputs_mtime_nsec = file_stat.st_mtim.tv_nsec;

                injected_inputs.clear();
                std::ifstream file("gpio_inputs.json");
                const Json_de inputs = Json_de::parse(file, nullptr, false);
                if (inputs.is_object())
                {
                    for (auto it = inputs.begin(); it != inputs.end(); ++it)
                    {
                        if (!it.value().is_number_integer()) continue;
                        try
                        {
                            injected_inputs[std::stoul(it.key())] = it.value().get<int>();
                        }
                        catch (const std::exception&) {}
                    }
                }
            }
        }
        else
        {
            injected_inputs.clear();
            inputs_ino = 0;
            inputs_size = -1;
            inputs_mtime_sec = 0;
            inputs_mtime_nsec = 0;
        }
    }

    const auto it = injected_inputs.find(pin_number);
    return (it != injected_inputs.end()) ? it->second : 0;
}


int CGPIOSim::digitalRead (uint pin_number)
{
    return testModeReadInput (pin_number);
}


bool CGPIOSim::setup ()
{
#if DE_SIM_BUILD
    // sim.truth_path is read from the module config once; the unit tests
    // open the writer themselves through initTruth(path, unit)
    initTruth();
#endif
    return true;
}


#if DE_SIM_BUILD

bool CGPIOSim::initTruth ()
{
    de::sim::DeSimContext& ctx = de::sim::context();
    if (!ctx.isSim()) ctx.load(de::CConfigFile::getInstance().GetConfigJSON());
    if (ctx.truthPath().empty()) return false;
    return initTruth(ctx.truthPath(), ctx.unit());
}


bool CGPIOSim::initTruth (const std::string& path, const std::string& unit)
{
    return de::sim::truthWriter().init(path, unit);
}


void CGPIOSim::onLocation (const Json_de& cmd)
{
    if (!cmd.is_object() || !cmd.contains("la") || !cmd.contains("ln")
        || !cmd["la"].is_number() || !cmd["ln"].is_number()) return;

    std::lock_guard<std::mutex> lock(m_sim_lock);
    m_lat = cmd["la"].get<double>() * 1e-7;
    m_lng = cmd["ln"].get<double>() * 1e-7;
    m_alt_m = (cmd.contains("r") && cmd["r"].is_number()) ? cmd["r"].get<double>() * 1e-3 : 0.0;
    m_has_pos = true;
}


void CGPIOSim::onPinChange (const PIN_CHANGE& change)
{
    if (change.cause != CAUSE_RELEASE || !change.changed) return;

    double lat, lng, alt_m;
    {
        std::lock_guard<std::mutex> lock(m_sim_lock);
        bool& in_release = m_in_release[change.pin];
        in_release = !in_release;
        // second changing write of the pulse = back to rest: no row
        if (!in_release) return;
        // no unit position yet: same as the stub, which writes no row
        if (!m_has_pos) return;
        lat = m_lat; lng = m_lng; alt_m = m_alt_m;
    }

    de::sim::truthWriter().writeDetection("payload", "payload", lat, lng, true,
    {
        {"cls",   "payload_drop"},
        {"alt_m", alt_m},
        {"pin",   change.pin}
    });
}

#endif
