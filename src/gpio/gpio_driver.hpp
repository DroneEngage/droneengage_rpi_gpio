#ifndef GPIO_DRIVER_H_
#define GPIO_DRIVER_H_

#include <algorithm>
#include <cctype>
#include <functional>
#include <iostream>
#include <mutex>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;
#define MAX_PWM 1024 // The user's desired input scale and preferred PWM range

#include "gpio_hw.hpp"


namespace de
{
namespace gpio
{

typedef enum {
    GENERIC     = 0,
    SYSTEM      = 1,
    COUNT       = 2   // Total number of valid GPIO types
} ENUM_GPIO_TYPE;


#ifdef TEST_MODE_NO_WIRINGPI_LINK
#define INPUT 0
#define OUTPUT 1
#define PWM_OUTPUT 2
#else
#include <wiringPi.h>
#endif

/**
    * 
    * *    INPUT			        0
    * *    OUTPUT			        1
    * *    PWM_OUTPUT		        2
    * *    PWM_MS_OUTPUT	        8
    * *    PWM_BAL_OUTPUT           9
    * *    GPIO_CLOCK		        3
    * *    SOFT_PWM_OUTPUT		    4
    * *    SOFT_TONE_OUTPUT	        5
    * *    PWM_TONE_OUTPUT		    6
    * *    PM_OFF		            7   // to input / release line
    *
* **/
typedef struct GPIO{
        uint pin_number;
        uint pin_mode;
        uint pin_value;
        uint pin_pwm_width;
        ENUM_GPIO_TYPE gpio_type;
        std::string pin_name;
    } GPIO;


/**
 * @brief Well-known pin names are lowercase (mission_planner/PROTOCOL.md
 * registry). Config and command names are accepted in any case and
 * normalized, never rejected for case.
 */
inline std::string gpioNormalizePinName (const std::string& name)
{
    std::string normalized = name;
    std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                   [](unsigned char c){ return static_cast<char>(std::tolower(c)); });
    return normalized;
}


/**
 * @brief 6520 single-pin status after a PORT_WRITE: only a GENERIC pin
 * emits, and only on a real change. A SYSTEM pin is module-owned
 * (well-known names registry) - a write to it sends no status event.
 */
inline bool gpioWriteTriggersStatusEvent (const GPIO& gpio, const uint new_value, const uint new_pwm_width)
{
    if (gpio.gpio_type == ENUM_GPIO_TYPE::SYSTEM) return false;
    if (gpio.pin_mode == OUTPUT)     return gpio.pin_value != new_value;
    if (gpio.pin_mode == PWM_OUTPUT) return gpio.pin_pwm_width != new_pwm_width;
    return false;
}


/**
 * @brief which surface caused a pin change (reported to the observer and
 * carried as "src" in gpio.* notifications).
 */
typedef enum {
    CAUSE_LEGACY  = 0,
    CAUSE_INVOKE  = 1,
    CAUSE_EVENT   = 2,
    CAUSE_PULSE   = 3,
    CAUSE_INPUT   = 4,
    CAUSE_RELEASE = 5
} ENUM_GPIO_CAUSE;


/**
 * @brief one observed pin write, delivered after the driver lock is
 * released for every non-configuration write - `changed` reports
 * whether the stored value or width actually changed.
 */
typedef struct PIN_CHANGE{
        uint pin;
        uint old_value;
        uint new_value;
        uint old_width;
        uint new_width;
        uint mode;
        ENUM_GPIO_CAUSE cause;
        bool changed;
    } PIN_CHANGE;


class CGPIODriver
    {
        public:

            static CGPIODriver& getInstance()
            {
                static CGPIODriver instance;

                return instance;
            }

            CGPIODriver(CGPIODriver const&)              = delete;
            void operator=(CGPIODriver const&)           = delete;

        
        private:

            CGPIODriver() 
            {

            }

            
        public:
            
            ~CGPIODriver ()
            {

            }
        

        public:

            bool init();
            bool uninit();

        public:

            void configurePort (const GPIO & gpio);
            void setPinMode (uint pin_number, uint pin_mode);
            int readPin (uint pin_number);
            void writePin (uint pin_number, uint pin_value, ENUM_GPIO_CAUSE cause = CAUSE_LEGACY);
            void writePWM(const uint pin_number, double freq, uint pin_pwm_width, ENUM_GPIO_CAUSE cause = CAUSE_LEGACY);

            const std::vector<GPIO> getGPIOStatus () const; 

            const GPIO* getGPIOByNumber (uint pin_number) const;
            const GPIO* getGPIOByName (const std::string& pin_name) const;

            bool getGPIOCopyByNumber (uint pin_number, GPIO& out) const;
            bool getGPIOCopyByName (const std::string& pin_name, GPIO& out) const;

            void changeGPIOByNumber (uint pin_number, uint pin_value, uint pin_pwm_width, ENUM_GPIO_CAUSE cause = CAUSE_LEGACY);

            /// set a pin's stored value/width without notifying the observer
            /// (input baselines; same silence rule as configurePort)
            void seedGPIOByNumber (uint pin_number, uint pin_value, uint pin_pwm_width);

            void setChangeObserver (std::function<void(const PIN_CHANGE&)> observer);

            /// GL-0211: name of the driver init() creates through
            /// CGpioHwFactory - the entry point sets it ("wiringpi",
            /// "sim"); unset picks the only registered driver (tests)
            inline void setHwDriverName (const std::string& name)
            {
                m_hw_driver_name = name;
            }


        private:

            void removeGPIOByNumber (uint pin_number);
            bool initGPIOFromConfigFile();

            GPIO* _getGPIOByNumber (uint pin_number) const;
            GPIO* _getGPIOByName (const std::string& pin_name) const;

        private:

            // guards m_gpio_array and friends; recursive because the
            // public mutators call each other (configurePort -> writePin)
            mutable std::recursive_mutex m_lock;
            std::vector<GPIO> m_gpio_array;

            // set after init(); called outside m_lock with a copied change
            std::function<void(const PIN_CHANGE&)> m_change_observer;
            // configurePort/init never notify the observer
            bool m_configuring = false;

            // GL-0211: the hardware backend behind the pin calls -
            // selected in init() through CGpioHwFactory under the name
            // the entry point gave setHwDriverName()
            CGpioHw* m_hw = nullptr;
            std::string m_hw_driver_name;

            // Base clock frequency for Raspberry Pi PWM (adjust if different)
            const uint32_t baseClock = 19200000;
            // Hardware limits for the clock divisor (adjust if different)
            const uint32_t MIN_PWM_CLOCK_DIVISOR = 2;
            const uint32_t MAX_PWM_CLOCK_DIVISOR = 4095;
            // Although MAX_PWM is 1024 for input, hardware might support larger range
            // Set this to the actual max supported by pwmSetRange if known and > 1024
            // If unsure, keeping it MAX_PWM limits low frequency but ensures compatibility
            const uint32_t MAX_HW_PWM_RANGE = 4096; // Example: Common max range
            
    };
}
}


#endif
