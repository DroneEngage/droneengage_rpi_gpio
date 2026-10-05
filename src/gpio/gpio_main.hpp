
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
#include <mutex>
#include <thread>
#include "gpio_caps.hpp"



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

        public:

            // Phase-3 (TASK-P3-05): "gpio" advert, optional "payload" advert
            void setupCapabilities (const std::string& ver);
            Json_de onCapabilityInvoke (const std::string& id, const std::string& ns,
                                        const std::string& act, const Json_de& params,
                                        std::string& err);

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
            
            bool m_exit_thread = true;
            
            CGPIODriver &m_gpio_driver = CGPIODriver::getInstance();

        private:

            bool resolvePin (const Json_de& pin, GPIO& gpio, std::string& err) const;
            Json_de invokeWrite (const Json_de& params, std::string& err);
            Json_de invokeRead (const Json_de& params, std::string& err);
            Json_de invokeRelease (std::string& err);
            void publishPinStateChanges ();

            // GPIO-Events: driver change observer -> went_on/went_off/changed
            const PIN_SURFACE* findSurfaceByPin (uint pin_number) const;
            const PIN_SURFACE* findSurfaceByKey (const std::string& key) const;
            void onPinChange (const PIN_CHANGE& change);
            void emitGpio (const std::string& key_verb, const Json_de& payload);

            bool m_caps_advertised = false;
            // config-time pin event surfaces, built once in setupCapabilities
            std::vector<PIN_SURFACE> m_surfaces;
            // nonces of the Sync_EventFire messages this module emitted
            // (self-echo filter for the GE-03 command consumer)
            CNonceRing m_emitted_nonces {64};
            // serializes invoke writes and the release pulse
            std::mutex m_write_lock;
            PAYLOAD_RELEASE_CONFIG m_payload;
            std::atomic<bool> m_releasing {false};
            // last published gpio state (only changed keys go out)
            std::mutex m_state_lock;
            Json_de m_last_state = Json_de::object();

        
    };
}
}
