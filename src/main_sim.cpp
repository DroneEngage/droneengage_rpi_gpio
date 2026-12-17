/*******************************************************************************************
 *
 * DroneEngage RPi GPIO Module - simulation entry point
 *
 * This file compiles into the de_rpi_gpio_sim target only. The entry
 * point exists in a sim build only; main.cpp provides moduleMain().
 *
 * */

#include "./de_common/de_platform/de_sim_gate.hpp"
#include "./gpio/gpio_hw.hpp"
#include "./gpio/gpio_sim.hpp"
#include "./gpio/gpio_driver.hpp"

extern int moduleMain (int argc, char *argv[]);

DE_EXPECT_SIM(true);
int main (int argc, char *argv[])
{
    // GL-0211: the sim-only driver registers here, so it stays out of
    // the production binary - only this entry point names it.
    // gpio_sim.cpp also registers "sim" itself, so the gpio unit tests
    // (no entry point) find it through the same factory.
    de::gpio::CGpioHwFactory::add("sim",
        []() -> de::gpio::CGpioHw* { return &de::gpio::CGPIOSim::getInstance(); });
    de::gpio::CGPIODriver::getInstance().setHwDriverName("sim");
    return moduleMain(argc, argv);
}
