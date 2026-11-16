/**
 * @file test_gpio_interlock.cpp
 * @brief D6 (MP-0433): the module-side release envelope - a
 *        payload.release invoke runs only while the unit is armed and
 *        flying, and the legacy GPIO_ACTION panel can never drive or
 *        re-configure a reserved release pin. Pure logic, no WiringPi,
 *        no bus.
 */

#include <iostream>

#include "../gpio_interlock.hpp"

using namespace de::gpio;

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::cerr << "FAIL: " << msg << std::endl; ++failures; } } while(0)

static GPIO mkPin (uint n, const std::string& name)
{
    GPIO g;
    g.pin_number = n; g.pin_mode = OUTPUT; g.pin_value = 0;
    g.pin_pwm_width = 0; g.gpio_type = GENERIC; g.pin_name = name;
    return g;
}

int main ()
{
    const std::set<std::string> reserved = {"release_servo", "drop_bay2"};
    std::string why;

    // release invoke: refused on the ground, allowed armed + flying
    {
        CGpioInterlock interlock;
        CHECK(!interlock.releaseAllowed(why), "release refused before any event");

        interlock.onVehicleEvent(DRONE_ARMED);
        CHECK(!interlock.releaseAllowed(why), "release refused armed but not flying");

        interlock.onVehicleEvent(DRONE_FLYING);
        CHECK(interlock.releaseAllowed(why),
              "release invoke from the supervisor runs armed and flying");

        interlock.onVehicleEvent(DRONE_LANDED);
        CHECK(!interlock.releaseAllowed(why), "release refused after landing");

        interlock.onVehicleEvent(DRONE_FLYING);
        interlock.onVehicleEvent(DRONE_DISARMED);
        CHECK(!interlock.releaseAllowed(why), "release refused after disarm");

        interlock.onVehicleEvent(DRONE_ARMED);
        interlock.onVehicleEvent(DRONE_FLYING);
        interlock.onVehicleEvent(DRONE_DISCONNECTED);
        CHECK(!interlock.releaseAllowed(why), "release refused after FC link lost");

        interlock.onVehicleEvent(DRONE_ARMED);
        interlock.onVehicleEvent(DRONE_FLYING);
        interlock.onVehicleEvent(DRONE_FCB_RESTARTED);
        CHECK(!interlock.releaseAllowed(why), "release refused after FCB restart");

        // non-vehicle names do not touch the state
        interlock.onVehicleEvent(DRONE_ARMED);
        interlock.onVehicleEvent(DRONE_FLYING);
        CHECK(!interlock.onVehicleEvent("gpio.led.on"), "pin events are not vehicle events");
        CHECK(interlock.releaseAllowed(why), "pin event does not drop the state");
    }

    // legacy panel: a reserved release pin refuses the write
    {
        const GPIO release_pin = mkPin(5, "release_servo");
        const GPIO plain_pin   = mkPin(6, "buzzer");

        CHECK(!CGpioInterlock::legacyWriteAllowed(release_pin, reserved, why),
              "legacy GPIO_ACTION on a reserved release pin is refused");
        CHECK(why.find("reserved") != std::string::npos, "refusal names the reservation");

        CHECK(CGpioInterlock::legacyWriteAllowed(plain_pin, reserved, why),
              "legacy GPIO_ACTION on a normal pin still writes");

        // a reserved pin refuses a re-configure, and no other pin may
        // take a reserved name
        const GPIO candidate = mkPin(5, "release_servo");
        CHECK(!CGpioInterlock::legacyConfigAllowed(candidate, "anything", reserved, why),
              "legacy PORT_CONFIG on the reserved pin is refused");
        CHECK(!CGpioInterlock::legacyConfigAllowed(plain_pin, "drop_bay2", reserved, why),
              "a pin may not take a reserved name");
        CHECK(CGpioInterlock::legacyConfigAllowed(plain_pin, "status_led", reserved, why),
              "a normal pin re-configures");
    }

    if (failures == 0) std::cout << "all tests passed" << std::endl;
    return failures;
}
