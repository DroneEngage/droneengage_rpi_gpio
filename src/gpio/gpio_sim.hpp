#ifndef GPIO_SIM_H_
#define GPIO_SIM_H_

/**
 * @brief GL-0211: the sim GPIO driver. Compiles into de_rpi_gpio_sim and
 *        the TEST_MODE_NO_WIRINGPI_LINK unit tests only - the production
 *        target never links this file, so no CGPIOSim symbol reaches
 *        bin/de_rpi_gpio.
 *
 * @details setup() is a no-op, pinMode/digitalWrite/pwm* do nothing (the
 * driver stores the pin state itself), and digitalRead() answers from
 * "gpio_inputs.json" in the working directory - the GE-05 input seam
 * moved out of gpio_driver.cpp unchanged.
 */

#include "gpio_hw.hpp"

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

        bool setup () override { return true; }
        void pinMode (uint, uint) override {}
        int  digitalRead (uint pin_number) override;
        void digitalWrite (uint, uint) override {}
        void pwmOff (uint) override {}
        void pwmSet (uint, uint32_t, uint32_t, uint32_t) override {}

    private:

        CGPIOSim () {}

};

}
}

#endif
