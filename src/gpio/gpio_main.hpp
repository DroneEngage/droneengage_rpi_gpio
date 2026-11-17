
#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_databus/de_module.hpp"
#include "../defines.hpp"

#include "gpio_facade.hpp"
#include "gpio_parser.hpp"
#include "gpio_driver.hpp"
#include "gpio_events.hpp"

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include <atomic>
#include <map>
#include <mutex>
#include <set>
#include <thread>
#include "gpio_caps.hpp"
#include "gpio_idem.hpp"
#include "gpio_interlock.hpp"



namespace de
{
namespace gpio
{

    /**
     * @brief 
     * 
     */
    class CGPIOMain
    {
        public:

            static CGPIOMain& getInstance()
            {
                static CGPIOMain instance;

                return instance;
            }

            CGPIOMain(CGPIOMain const&)               = delete;
            void operator=(CGPIOMain const&)         = delete;

        
        private:

            CGPIOMain() 
            {

            }

            
        public:
            
            ~CGPIOMain ()
            {

            }
        
        public:
            
            bool init (const std::string& module_key);
            bool uninit ();
            void loopScheduler();

            // GE-03: gpio.<pin>.<verb> Sync_EventFire command consumer
            void onEventCommand (const Json_de& andruav_message);

            // legacy GPIO_ACTION PORT_WRITE serialized under m_write_lock;
            // false = refused (a reserved release pin is never driven
            // by the legacy panel - D6)
            bool writeLegacy (uint pin_number, uint value, bool pwm, uint pwm_width);

            // D6: legacy GPIO_ACTION PORT_CONFIG gate - a reserved pin
            // refuses a re-configure and a reserved name is refused too
            bool legacyConfigAllowed (const GPIO& candidate, std::string& why) const;

        public:

            // Phase-3 (TASK-P3-05): "gpio" advert, optional "payload" advert
            void setupCapabilities (const std::string& ver);
            Json_de onCapabilityInvoke (const std::string& id, const std::string& ns,
                                        const std::string& act, const Json_de& params,
                                        std::string& err);

#ifdef TEST_MODE_NO_WIRINGPI_LINK
        public:
            // test seam (DE-0204/DE-0182): reload the persisted actuation
            // cache the way setupCapabilities does at boot - a second call
            // on a fresh CGpioActuationCache state models a module restart
            void testReloadActuationCache (const std::string& path)
            {
                m_actuation_cache.load(path);
            }
#endif

        public:
            

            
            /**
             * @brief Get the ModuleKey 
             * 
             * @return const std::string& 
             */
            inline const std::string& getModuleKey () const
            {
                return m_module_key;
            };  


        private:

            u_int64_t m_counter = 0;
            std::thread m_scheduler_thread;

            std::string m_module_key;
            
            std::atomic<bool> m_exit_thread {true};
            
            CGPIODriver &m_gpio_driver = CGPIODriver::getInstance();

        private:

            bool resolvePin (const Json_de& pin, GPIO& gpio, std::string& err) const;
            Json_de invokeWrite (const Json_de& params, std::string& err);
            Json_de invokeRead (const Json_de& params, std::string& err);
            Json_de invokeRelease (const Json_de& params, std::string& err);
            Json_de invokeReleaseBay (const PAYLOAD_RELEASE_CONFIG& bay, std::string& err);
            Json_de invokePin (const PIN_SURFACE& surface, const Json_de& params, std::string& err);
            Json_de actuationInvoke (const std::string& id,
                                     const std::function<Json_de()>& run,
                                     std::string& err);
            void publishPinStateChanges ();
            void pollInputs ();

            // GPIO-Events: driver change observer -> went_on/went_off/changed
            const PIN_SURFACE* findSurfaceByPin (uint pin_number) const;
            const PIN_SURFACE* findSurfaceByKey (const std::string& key) const;
            void onPinChange (const PIN_CHANGE& change);
            void emitGpio (const std::string& key_verb, const Json_de& payload);

            // GE-03: pulse worker shared by the pulse verb, per-pin do
            // actions and payload.release
            void logEventOnce (const std::string& key, const std::string& verb,
                               const std::string& reason);
            bool pinBusyAcquire (uint pin_number);
            void pinBusyRelease (uint pin_number);
            bool startPulse (const PIN_SURFACE& surface, uint pulse_ms);
            void runPulse (const PIN_SURFACE surface, uint pulse_ms);

            /// RAII scope for one pulse counted in m_pulses_in_flight:
            /// the caller takes the busy flag and bumps the count itself
            /// (a startPulse bump must land before its worker detaches),
            /// the dtor releases both wherever the scope ends
            struct PULSE_IN_FLIGHT
            {
                CGPIOMain& m_main;
                const uint m_pin;
                PULSE_IN_FLIGHT (CGPIOMain& main, const uint pin)
                    : m_main(main), m_pin(pin) {}
                ~PULSE_IN_FLIGHT ()
                {
                    m_main.pinBusyRelease(m_pin);
                    --m_main.m_pulses_in_flight;
                }
            };

            std::atomic<bool> m_caps_advertised {false};
            // config-time pin event surfaces, built once in setupCapabilities
            std::vector<PIN_SURFACE> m_surfaces;
            // nonces of the Sync_EventFire messages this module emitted
            // (self-echo filter for the GE-03 command consumer)
            CNonceRing m_emitted_nonces {64};
            // nonces of inbound Sync_EventFire messages already consumed
            CNonceRing m_inbound_nonces {256};
            // ignored event commands logged once per (key, verb, reason)
            std::mutex m_log_once_lock;
            std::set<std::string> m_log_once;
            // lock order, outermost first: m_write_lock -> m_pulse_lock
            // -> m_state_lock -> driver m_lock (the change observer runs
            // outside the driver lock, so driver m_lock is always a leaf)
            // per-pin in-flight flag (event pulses + payload.release share it)
            // and write generation bumped by every non-pulse write
            std::mutex m_pulse_lock;
            std::map<uint, bool> m_pin_busy;
            std::map<uint, uint64_t> m_pin_gen;
            std::atomic<int> m_pulses_in_flight {0};
            // set first in uninit; startPulse and the invokePin pulse
            // path refuse new pulses once it is on
            std::atomic<bool> m_stopping {false};
            // serializes invoke writes and the release pulse
            std::mutex m_write_lock;
            // TASK-EV-PAY Part B: the configured payload bays
            // (payload_release object or array); empty = provider off
            std::vector<PAYLOAD_RELEASE_CONFIG> m_payload_bays;
            // TASK-EV-PAY: every bay's release pin name (empty when no
            // release is configured) and the surface keys they would have
            // had - both checked by the invoke and event-command guards
            std::set<std::string> m_reserved_pins;
            std::set<std::string> m_reserved_pin_keys;
            // last published gpio state (only changed keys go out)
            std::mutex m_state_lock;
            Json_de m_last_state = Json_de::object();
            // D16: persisted actuation results - replayed on a resend
            // after a module restart so the pin never actuates twice
            CGpioActuationCache m_actuation_cache;
            // D6: armed/flying from DRONE_* Sync_EventFire names; the
            // payload.release invoke checks it before the pulse
            CGpioInterlock m_interlock;

        
    };
}
}
