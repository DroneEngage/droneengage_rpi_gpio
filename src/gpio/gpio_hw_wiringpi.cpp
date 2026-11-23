/**
 * @brief GL-0211: the wiringPi backend of the CGpioHw seam. Compiles
 *        into the production target only - every wiringPi call of the
 *        old gpio_driver.cpp TEST_MODE_NO_WIRINGPI_LINK blocks lives
 *        here now.
 */

#include <wiringPi.h>

#include "gpio_hw.hpp"

using namespace de::gpio;

bool CGpioHwWiringPi::setup ()
{
    return (wiringPiSetupGpio () != -1);
}

void CGpioHwWiringPi::pinMode (uint pin_number, uint pin_mode)
{
    ::pinMode (pin_number, pin_mode);
    if (pin_mode == OUTPUT)
    {
        pullUpDnControl (pin_number, PUD_DOWN);
    }
    else if (pin_mode == INPUT)
    {
        pullUpDnControl (pin_number, PUD_UP); // Enable pull-up resistor on button
    }
}

int CGpioHwWiringPi::digitalRead (uint pin_number)
{
    return ::digitalRead (pin_number);
}

void CGpioHwWiringPi::digitalWrite (uint pin_number, uint pin_value)
{
    ::digitalWrite (pin_number, pin_value);
}

void CGpioHwWiringPi::pwmOff (uint pin_number)
{
    ::pwmWrite (pin_number, 0);
}

void CGpioHwWiringPi::pwmSet (uint pin_number, uint32_t clock_divisor,
                              uint32_t pwm_range, uint32_t pwm_value)
{
    ::pwmSetMode (PWM_MODE_MS);      // Mark:Space mode is common
    ::pwmSetClock (clock_divisor);   // Set the calculated clock divisor
    ::pwmSetRange (pwm_range);       // Set the calculated range (resolution)
    ::pwmWrite (pin_number, pwm_value); // Set the scaled duty cycle
}
