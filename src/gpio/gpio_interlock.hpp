#ifndef GPIO_INTERLOCK_HPP
#define GPIO_INTERLOCK_HPP

/**
 * @file gpio_interlock.hpp
 * @brief D6 (MP-0433): the module-side release envelope. A payload
 *        release pin moves only on a capability invoke while the unit is
 *        armed and flying; the legacy GPIO_ACTION panel can never drive
 *        or re-configure a reserved (release) pin. Pure logic, no
 *        WiringPi, no bus.
 */

#include <atomic>
#include <set>
#include <string>

#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_databus/sync_fire_events.hpp"
#include "gpio_caps.hpp"

namespace de
{
namespace gpio
{

/**
 * @brief armed/flying tracking plus the reserved-pin gate.
 * Feed every Sync_EventFire envelope through onVehicleEventFire; a
 * DRONE_* name updates the state only when a module sent the event on
 * the intermodule bus (DE-0188), anything else returns false so the
 * caller goes on with its own parse. Fail closed: FCB restart or a
 * lost FC link drops both flags until fresh events arrive.
 */
class CGpioInterlock
{
    public:

        /// @brief DE-0188: a DRONE_* name counts only when the
        ///        Sync_EventFire came from a module on the intermodule
        ///        bus - "ty" is CMD_TYPE_INTERMODULE and "GU" carries
        ///        the sender module key (de_mavlink's shape). A
        ///        GCS-routed fire (operator 1086, server relay) has no
        ///        module sender and must never move the release gate.
        static bool vehicleEventSenderTrusted (const Json_de& andruav_message)
        {
            const bool intermodule_route =
                andruav_message.contains(INTERMODULE_ROUTING_TYPE)
                && andruav_message[INTERMODULE_ROUTING_TYPE].is_string()
                && (andruav_message[INTERMODULE_ROUTING_TYPE].get<std::string>() == CMD_TYPE_INTERMODULE);
            const bool has_sender_key =
                andruav_message.contains(INTERMODULE_MODULE_KEY)
                && andruav_message[INTERMODULE_MODULE_KEY].is_string()
                && !andruav_message[INTERMODULE_MODULE_KEY].get<std::string>().empty();
            return intermodule_route && has_sender_key;
        }

        /// @brief feed a whole Sync_EventFire envelope; true when its
        ///        "ms.d" name was consumed as a vehicle event. An
        ///        untrusted sender is refused before the name is read.
        bool onVehicleEventFire (const Json_de& andruav_message)
        {
            if (!vehicleEventSenderTrusted(andruav_message)) return false;
            if (!andruav_message.contains(ANDRUAV_PROTOCOL_MESSAGE_CMD)
                || !andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD].is_object()) return false;
            const Json_de& cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];
            if (!cmd.contains("d") || !cmd["d"].is_string()) return false;
            return onVehicleEvent(cmd["d"].get<std::string>());
        }

        /// @brief consume a Sync_EventFire name; true when it was a
        ///        vehicle-state event (the caller must not parse it on).
        bool onVehicleEvent (const std::string& d)
        {
            if (d == DRONE_ARMED)
            {
                m_armed = true;
                return true;
            }
            if (d == DRONE_DISARMED)
            {
                m_armed = false;
                m_flying = false;
                return true;
            }
            if (d == DRONE_FLYING)
            {
                // a flying unit is an armed unit
                m_armed = true;
                m_flying = true;
                return true;
            }
            if (d == DRONE_LANDED)
            {
                m_flying = false;
                return true;
            }
            if (d == DRONE_FCB_RESTARTED || d == DRONE_DISCONNECTED)
            {
                m_armed = false;
                m_flying = false;
                return true;
            }
            return false;
        }

        /// @brief the release envelope: a payload.release invoke runs
        ///        only while the unit is armed and flying.
        bool releaseAllowed (std::string& why) const
        {
            if (!m_armed.load())
            {
                why = "payload.release refused: unit is not armed";
                return false;
            }
            if (!m_flying.load())
            {
                why = "payload.release refused: unit is not flying";
                return false;
            }
            return true;
        }

        /// @brief legacy GPIO_ACTION PORT_WRITE gate: a reserved
        ///        (release) pin refuses the write - the panel can never
        ///        actuate the release.
        static bool legacyWriteAllowed (const GPIO& gpio,
                                        const std::set<std::string>& reserved_pins,
                                        std::string& why)
        {
            if (gpioPinIsReserved(gpio, reserved_pins))
            {
                why = "pin '" + gpio.pin_name + "' is reserved for payload.release";
                return false;
            }
            return true;
        }

        /// @brief legacy GPIO_ACTION PORT_CONFIG gate: a reserved pin
        ///        refuses a re-configure (its name is the reservation),
        ///        and no other pin may take a reserved name.
        static bool legacyConfigAllowed (const GPIO& existing,
                                         const std::string& new_name,
                                         const std::set<std::string>& reserved_pins,
                                         std::string& why)
        {
            if (gpioPinIsReserved(existing, reserved_pins))
            {
                why = "pin '" + existing.pin_name + "' is reserved for payload.release";
                return false;
            }
            if (reserved_pins.count(new_name) > 0)
            {
                why = "name '" + new_name + "' is reserved for payload.release";
                return false;
            }
            return true;
        }

    private:

        std::atomic<bool> m_armed {false};
        std::atomic<bool> m_flying {false};
};

}
}
#endif
