#ifndef GPIO_SIM_H_
#define GPIO_SIM_H_

/**
 * @brief GL-0211: the sim GPIO driver. Compiles into de_rpi_gpio_sim and
 *        the TEST_MODE_NO_WIRINGPI_LINK unit tests only - the production
 *        target never links this file, so no CGPIOSim symbol reaches
 *        bin/de_rpi_gpio.
 *
 * @details setup() opens the sim truth file (sim build only), pinMode/digitalWrite/pwm* do nothing (the
 * driver stores the pin state itself), and digitalRead() answers from
 * "gpio_inputs.json" in the working directory - the GE-05 input seam
 * moved out of gpio_driver.cpp unchanged.
 */

#include "gpio_hw.hpp"
#include "../de_common/de_platform/de_sim_gate.hpp"

#if DE_SIM_BUILD
#include <map>
#include <mutex>
#include <string>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "gpio_driver.hpp"
#endif

namespace de
{
namespace gpio
{

class CGPIOSim : public CGpioHw
{
    public:

        static CGPIOSim& getInstance()
        {
            static CGPIOSim instance;

            return instance;
        }

        CGPIOSim(CGPIOSim const&)              = delete;
        void operator=(CGPIOSim const&)        = delete;

    public:

        bool setup () override;
        void pinMode (uint, uint) override {}
        int  digitalRead (uint pin_number) override;
        void digitalWrite (uint, uint) override {}
        void pwmOff (uint) override {}
        void pwmSet (uint, uint32_t, uint32_t, uint32_t) override {}

#if DE_SIM_BUILD
    public:

        /// GL-0212: load the "sim" config block and open truth.jsonl
        /// (sim.truth_path). Called from setup(); false when no truth
        /// path is configured or the file cannot be opened.
        bool initTruth ();

        /// GL-0212: open the truth writer on an explicit path (tests).
        bool initTruth (const std::string& path, const std::string& unit);

        /// GL-0212: remember the unit position from a 9102 location
        /// message (la/ln in 1e-7 deg, r in mm). Same fields as the
        /// other modules read; no pose feed kind exists.
        void onLocation (const Json_de& cmd);

        /// GL-0212: pin-change hook. One payload_drop truth row per
        /// release - the first changing CAUSE_RELEASE write of a pulse.
        /// The rest write and every other cause write no row.
        void onPinChange (const PIN_CHANGE& change);

    private:

        std::mutex m_sim_lock;
        bool   m_has_pos = false;
        double m_lat = 0.0;
        double m_lng = 0.0;
        double m_alt_m = 0.0;
        /// pins whose release pulse has started and not yet returned to rest
        std::map<uint, bool> m_in_release;
#endif

    private:

        CGPIOSim () {}

};

}
}

#endif
