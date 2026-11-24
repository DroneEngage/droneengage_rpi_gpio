#include "../global.hpp"
#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "gpio_parser.hpp"
#include "gpio_facade.hpp"
#include "gpio_main.hpp"
#if DE_SIM_BUILD
#include "gpio_sim.hpp"
#endif

using namespace de::gpio;



/// @brief Parses & executes messages received from uavos_comm"
/// @param parsed JSON message received from uavos_comm 
/// @param full_message 
/// @param full_message_length 
void CGPIOParser::parseCommand(Json_de &andruav_message, const char *full_message, const int &full_message_length, int messageType, uint32_t permission)
{
    const Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    #ifdef DEBUG
    std::cout << _INFO_CONSOLE_TEXT << "RXmessage:" << _LOG_CONSOLE_BOLD_TEXT << andruav_message.dump() << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif    
    

    switch (messageType)
        {
            case TYPE_AndruavMessage_GPIO_ACTION:
            {
                /**
                * @brief This is a general purpose message 
                * 
                * a: P2P_ACTION_ ... commands
                * 
                */

                const Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];
        
                if (cmd.contains("i")) 
                {   // if module_key is specified then check if it is the same as the current module key.

                    const std::string module_key = cmd["i"].get<std::string>(); 
                    
                    de::gpio::CGPIOMain& cGPIOMain = de::gpio::CGPIOMain::getInstance();
                    if (module_key != cGPIOMain.getModuleKey())
                    {
                        // Module key mismatch
                        return;
                    }
                }

                if (!cmd.contains("a") || !cmd["a"].is_number_integer()) return ;
                    
                

                switch (cmd["a"].get<int>())
                {
                    case GPIO_ACTION_PORT_CONFIG:
                    {
                        /**
                         * 'm': set mode 
                         * 
                         * *    INPUT			        0
                         * *    OUTPUT			        1
                         * *    PWM_OUTPUT		        2
                         * *    PWM_MS_OUTPUT	        8
                         * *    PWM_BAL_OUTPUT          9
                         * *    GPIO_CLOCK		        3
                         * *    SOFT_PWM_OUTPUT		    4
                         * *    SOFT_TONE_OUTPUT	    5
                         * *    PWM_TONE_OUTPUT		    6
                         * *    PM_OFF		            7   // to input / release line
                         *  
                         * 'n': gpio name
                         * 'p': gpio number
                         * 'v': value [used in write mode.]
                         * 'r': read
                         */

                        if (!cmd.contains("p")) return ; // missing parameters

                        GPIO gpio;
                        gpio.pin_number = cmd["p"].get<int>();
                        gpio.pin_mode = cmd["m"].get<int>();
                        if (cmd.contains("v"))
                        {
                            gpio.pin_value = cmd["v"].get<int>();
                        }
                        if (cmd.contains("n") && cmd["n"].is_string())
                        {
                            gpio.pin_name = gpioNormalizePinName(cmd["n"].get<std::string>());
                        }

                        // D6: a reserved release pin refuses the legacy
                        // re-configure (the reservation is by name)
                        std::string config_why;
                        if (!de::gpio::CGPIOMain::getInstance().legacyConfigAllowed(gpio, config_why))
                        {
                            std::cout << _INFO_CONSOLE_TEXT << "GPIO_ACTION PORT_CONFIG refused: "
                                      << config_why << _NORMAL_CONSOLE_TEXT_ << std::endl;
                            break;
                        }

                        m_gpio_driver.configurePort (gpio);

                        // Send updated GPIO Status
                        CGPIO_Facade::getInstance().API_sendGPIOStatus("", true);

                    }
                    break;

                    case GPIO_ACTION_PORT_WRITE:
                    {
                        /**
                         * 'n': gpio name       // 1st priority
                         * 'p': gpio number     // 2nd priority
                         * 'v': value           // mandatory
                         */

                        // Mandatory value check
                        if (!cmd.contains("v")) return;

                        // Extract the GPIO value
                        const uint value = cmd["v"].get<int>();
                        
                        // Find the GPIO object
                        GPIO gpio;
                        bool found = false;
                        if (cmd.contains("n")) {
                            // Priority for named GPIO
                            found = m_gpio_driver.getGPIOCopyByName(gpioNormalizePinName(cmd["n"].get<std::string>()), gpio);
                        } else if (cmd.contains("p")) {
                            // Fallback to GPIO number
                            found = m_gpio_driver.getGPIOCopyByNumber(cmd["p"].get<uint>(), gpio);
                        }

                        // Validate GPIO
                        if (!found) return; // GPIO not found


                        // Determine if an event should be triggered
                        bool trigger_event = false;
                        
                        
                        // Handle GPIO write based on mode
                        if (gpio.pin_mode == OUTPUT) {
                            trigger_event = gpioWriteTriggersStatusEvent(gpio, value, 0);
                            de::gpio::CGPIOMain::getInstance().writeLegacy(gpio.pin_number, value, false, 0);
                        } else if (gpio.pin_mode == PWM_OUTPUT) {
                            // PWM mode requires PWM width
                            if (!cmd.contains("d")) return;

                            const uint pwm_width = cmd["d"].get<uint>();
                            trigger_event = gpioWriteTriggersStatusEvent(gpio, value, pwm_width);

                            de::gpio::CGPIOMain::getInstance().writeLegacy(gpio.pin_number, value, true, pwm_width);
                        }
                        

                        // Send updated GPIO Status
                        if (trigger_event)
                        {
                            GPIO updated;
                            if (m_gpio_driver.getGPIOCopyByNumber(gpio.pin_number, updated))
                            {
                                CGPIO_Facade::getInstance().API_sendSingleGPIOStatus("", updated, false);
                            }
                        }
                    }
                    break;

                    case GPIO_ACTION_PORT_READ:
                    {
                        // TODO should reply to sender with a message contains value.

                        
                    }
                    break;

                    default:
                    {

                    }
                    break;                 


                };
            }
            break;


            case TYPE_AndruavMessage_GPIO_REMOTE_EXECUTE:
            {
                const int subCommand = cmd["a"].get<int>();
                switch (subCommand)
                {

                    case TYPE_AndruavMessage_GPIO_STATUS:
                        if (cmd.contains("p")) {
                            GPIO gpio;
                            if (m_gpio_driver.getGPIOCopyByNumber(cmd["p"].get<uint>(), gpio))
                            {
                                CGPIO_Facade::getInstance().API_sendSingleGPIOStatus("", gpio, false);
                                break;
                            }
                            // if pin number is not found then send all GPIO status
                        }

                        CGPIO_Facade::getInstance().API_sendGPIOStatus("", false);

                    break;

                    default:
                    break;
                }
            }
            break;


            case TYPE_AndruavMessage_Sync_EventFire:
            {
                // gpio.<pin>.<verb> commands (mission emits, module events,
                // operator fires). Never blocks the receive thread.
                // The whole envelope goes down: DE-0188 checks the
                // sender before DRONE_* names may move the release gate.
                de::gpio::CGPIOMain::getInstance().onEventCommand(andruav_message);
            }
            break;

#if DE_SIM_BUILD
            case TYPE_AndruavModule_Location_Info:
            {
                // GL-0212: the unit position for the payload_drop truth
                // row. Sim build only - the production target has no case.
                de::gpio::CGPIOSim::getInstance().onLocation(cmd);
            }
            break;
#endif

            default:
            {

            }
            break;
        }
}


void CGPIOParser::parseRemoteExecute(Json_de &andruav_message)
{
    const Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    if (!validateField(cmd, "C", Json_de::value_t::number_unsigned))
        return;

#ifdef DEBUG
    const int remoteCommand = cmd["C"].get<int>();
    std::cout << "cmd: " << remoteCommand << std::endl;
#endif
}
