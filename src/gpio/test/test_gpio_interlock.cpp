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

    // DE-0188: a DRONE_* name moves the gate only from a module on the
    // intermodule bus (ty "uv" + GU sender key - de_mavlink's shape);
    // an operator or GCS-routed fire is refused before the name is read
    {
        CGpioInterlock gated;
        gated.setTrustedSenderKey("de-mavlink-module-key");

        // operator fire: fresh CMD_COMM_INDIVIDUAL envelope, no module key
        const Json_de operator_armed = {
            {INTERMODULE_ROUTING_TYPE, CMD_COMM_INDIVIDUAL},
            {ANDRUAV_PROTOCOL_MESSAGE_CMD, {{"d", DRONE_ARMED}}}
        };
        CHECK(!gated.onVehicleEventFire(operator_armed),
              "operator-fired DRONE_ARMED is not consumed");
        CHECK(!gated.releaseAllowed(why), "gate stays closed after an operator fire");

        // intermodule route but no sender key: refused too
        const Json_de keyless_flying = {
            {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE},
            {ANDRUAV_PROTOCOL_MESSAGE_CMD, {{"d", DRONE_FLYING}}}
        };
        CHECK(!gated.onVehicleEventFire(keyless_flying),
              "a module-bus fire with no sender key is not consumed");
        CHECK(!gated.releaseAllowed(why), "gate stays closed without a sender key");

        // another module on the bus (a key that is not de_mavlink's)
        {
            const Json_de other_armed = {
                {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE},
                {INTERMODULE_MODULE_KEY, "some-other-module-key"},
                {ANDRUAV_PROTOCOL_MESSAGE_CMD, {{"d", DRONE_ARMED}}}
            };
            const Json_de other_flying = {
                {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE},
                {INTERMODULE_MODULE_KEY, "some-other-module-key"},
                {ANDRUAV_PROTOCOL_MESSAGE_CMD, {{"d", DRONE_FLYING}}}
            };
            CHECK(!gated.onVehicleEventFire(other_armed), "DRONE_ARMED from another module is not consumed");
            CHECK(!gated.onVehicleEventFire(other_flying), "DRONE_FLYING from another module is not consumed");
            CHECK(!gated.releaseAllowed(why), "gate stays closed after other-module fires");
        }

        // no trusted key configured: even a keyed module-bus fire is refused
        {
            CGpioInterlock unset;
            const Json_de armed = {
                {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE},
                {INTERMODULE_MODULE_KEY, "de-mavlink-module-key"},
                {ANDRUAV_PROTOCOL_MESSAGE_CMD, {{"d", DRONE_ARMED}}}
            };
            CHECK(!unset.onVehicleEventFire(armed), "unset fcb_module_key trusts no sender");
        }

        // the same names from de_mavlink open the gate
        const Json_de mavlink_armed = {
            {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE},
            {INTERMODULE_MODULE_KEY, "de-mavlink-module-key"},
            {ANDRUAV_PROTOCOL_MESSAGE_CMD, {{"d", DRONE_ARMED}}}
        };
        const Json_de mavlink_flying = {
            {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE},
            {INTERMODULE_MODULE_KEY, "de-mavlink-module-key"},
            {ANDRUAV_PROTOCOL_MESSAGE_CMD, {{"d", DRONE_FLYING}}}
        };
        CHECK(gated.onVehicleEventFire(mavlink_armed), "module-bus DRONE_ARMED is consumed");
        CHECK(gated.onVehicleEventFire(mavlink_flying), "module-bus DRONE_FLYING is consumed");
        CHECK(gated.releaseAllowed(why), "gate opens on module-bus ARMED + FLYING");

        // a foreign DRONE_LANDED does not drop the open gate
        const Json_de operator_landed = {
            {INTERMODULE_ROUTING_TYPE, CMD_COMM_INDIVIDUAL},
            {ANDRUAV_PROTOCOL_MESSAGE_CMD, {{"d", DRONE_LANDED}}}
        };
        CHECK(!gated.onVehicleEventFire(operator_landed),
              "operator-fired DRONE_LANDED is not consumed");
        CHECK(gated.releaseAllowed(why), "gate unchanged by a foreign DRONE_LANDED");

        // a non-vehicle name on the module bus still falls through
        const Json_de module_pin_event = {
            {INTERMODULE_ROUTING_TYPE, CMD_TYPE_INTERMODULE},
            {INTERMODULE_MODULE_KEY, "de-mavlink-module-key"},
            {ANDRUAV_PROTOCOL_MESSAGE_CMD, {{"d", "gpio.led.on"}}}
        };
        CHECK(!gated.onVehicleEventFire(module_pin_event),
              "pin events on the module bus fall through");
        CHECK(gated.releaseAllowed(why), "pin event does not drop the gate");
    }

    if (failures == 0) std::cout << "all tests passed" << std::endl;
    return failures;
}
