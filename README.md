
[![Ardupilot Cloud EcoSystem](https://cloud.ardupilot.org/_static/ardupilot_logo.png "Ardupilot Cloud EcoSystem")](https://cloud.ardupilot.org "Ardupilot Cloud EcoSystem") **Drone Engage** is part of Ardupilot Cloud Eco System

------------

![Drone Engage GPIO Module](resources/de_logo_title.png) 

# Drone Engage RPI-GPIO Module

DroneEngage-RPI-GPIO is a Drone Engage plugin module that enables DroneEngage to control GPIO ports of RPI.
The module uses RPI GPIO as on-off ports to controll leds, buzzer, motors ...etc.

 

# Build the Code

**Prerequisits**

    sudo apt update
    
    sudo apt install git
    
    sudo apt install cmake
   
    cd ~
    
    git clone https://github.com/HefnySco/WiringPi.git
    
    cd ~/WiringPi
    
    ./build

    cd ~

    git clone https://github.com/DroneEngage/droneengage_rpi_gpio.git
    
    cd droneengage_rpi_gpio
    
    mkdir build
    cd build
    cmake -D CMAKE_BUILD_TYPE=DEBUG  -DCMAKE_VERBOSE_MAKEFILE:BOOL=ON   ../
    make 


To compile on your laptop without linking to wiringpi you can use


    cmake -D CMAKE_BUILD_TYPE=DEBUG  -DCMAKE_VERBOSE_MAKEFILE:BOOL=ON  -DTEST_MODE_NO_WIRINGPI_LINK:BOOL=ON ../

      
    
# Configuration File

*de_rpi_gpio.config.module.json* is used to define ports.

    {
           "gpio": 7,            			// GPIO Port Number.
           "mode": 1,            			// 1 OUTPUT mode.
           "value": 1,           			// 1 ON-at startup.
           "gpio_type": 1,       			// 1 System Port
           "name": "power_led"    			// Port Name 
    }

**System Port** means that it is part of DroneEngage system, such as Power/Connection LED. CameraLeds ...etc.
**Port Name:** Some of them are reserver such as power_led, others can be of any name. The main purpose of them is to enable other module uses port names to turn on/off if these port exist on the system.

    {
	    "gpio": 11,
	    "mode": 1,
	    "value": 1,
	    "gpio_type": 1, // 1 System Port
	    "name": "camera_flash"  //Camera module uses it as flash
    },

    {
	    "gpio": 12,
	    "mode": 1,
	    "value": 0,
	    "gpio_type": 0, // 0 Generic Port
	    "name": "my_gpio"  // any custom gpio for any purpose.
    },

**Event-surface keys** (all optional, per pin):

    "events": false      // gates the pin's whole event surface: no
                         // gpio.<pin>.went_on/went_off/changed notifications
                         // and no gpio.<pin>.<verb> event commands.
                         // Default is ON for a generic port and OFF for a
                         // System Port (gpio_type: 1), so e.g. power_led
                         // emits nothing. Does not block PORT_WRITE or the
                         // gpio.<pin> capability action.
    "debounce_ms": 50    // input pins: ms a change must hold before it counts.
                         // The first reading after start is the baseline,
                         // not an edge: it is stored silently, so an input
                         // already high at boot emits nothing and its first
                         // real change still counts.
    "pulse_ms": 500      // default length of the "pulse" command (1..4000 ms).
                         // Any explicit write during a pulse wins: the
                         // pulse skips its restore, whether the write
                         // changed the level or not.
    "active_low": false  // ON drives the line LOW (active-low relays).

PWM pins: "value" is the frequency (Hz) and is remembered — after a
legacy PORT_WRITE off (v:0) a gpio.<pin>.on/set still finds it.
"width" is also the remembered ON width used by "on".

