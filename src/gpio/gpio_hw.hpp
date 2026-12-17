#ifndef GPIO_HW_H_
#define GPIO_HW_H_

/**
 * @brief GL-0211: the GPIO hardware driver interface. CGPIODriver keeps
 *        the pin bookkeeping; everything that touches real hardware goes
 *        through this seam.
 *
 * @details One backend per binary, selected through the GL-0207 driver
 * factory (de_driver_factory.hpp):
 *
 *     "wiringpi" -> CGpioHwWiringPi (gpio_hw_wiringpi.cpp) - the
 *                   production target only, never compiled without
 *                   wiringPi.
 *     "sim"      -> CGPIOSim (gpio_sim.cpp) - de_rpi_gpio_sim and the
 *                   TEST_MODE_NO_WIRINGPI_LINK unit tests only.
 *
 * The entry points register their own driver (main.cpp registers
 * "wiringpi", main_sim.cpp registers "sim"), so a binary never names a
 * driver it does not carry. CGPIODriver::init() creates the one its
 * build was compiled for.
 */

#include <sys/types.h>

#include "../de_common/de_platform/de_driver_factory.hpp"

namespace de
{
namespace gpio
{

class CGpioHw
{
    public:

        virtual ~CGpioHw () = default;

        /// board setup (wiringPiSetupGpio); false on failure
        virtual bool setup () = 0;

        /// pin mode (INPUT/OUTPUT/PWM_OUTPUT); the pull-resistor wiring
        /// is part of the mode - the backend owns it
        virtual void pinMode (uint pin_number, uint pin_mode) = 0;

        virtual int  digitalRead (uint pin_number) = 0;
        virtual void digitalWrite (uint pin_number, uint pin_value) = 0;

        /// stop PWM output on a pin
        virtual void pwmOff (uint pin_number) = 0;

        /// mark:space PWM with the driver's calculated clock divisor,
        /// range and duty value
        virtual void pwmSet (uint pin_number, uint32_t clock_divisor,
                             uint32_t pwm_range, uint32_t pwm_value) = 0;
};


/// driver-name -> hardware driver (GL-0207 factory). One registry per
/// binary: main.cpp registers "wiringpi", main_sim.cpp registers "sim".
using CGpioHwFactory = de::helpers::DeDriverFactory<CGpioHw*>;


/// the wiringPi backend - gpio_hw_wiringpi.cpp compiles into the
/// production target only; a sim target never links it
class CGpioHwWiringPi : public CGpioHw
{
    public:

        static CGpioHwWiringPi& getInstance()
        {
            static CGpioHwWiringPi instance;

            return instance;
        }

        CGpioHwWiringPi(CGpioHwWiringPi const&)              = delete;
        void operator=(CGpioHwWiringPi const&)               = delete;

    public:

        bool setup () override;
        void pinMode (uint pin_number, uint pin_mode) override;
        int  digitalRead (uint pin_number) override;
        void digitalWrite (uint pin_number, uint pin_value) override;
        void pwmOff (uint pin_number) override;
        void pwmSet (uint pin_number, uint32_t clock_divisor,
                     uint32_t pwm_range, uint32_t pwm_value) override;

    private:

        CGpioHwWiringPi () {}

};

}
}

#endif
