#include <iostream>
#include <signal.h>
#include <ctime>
// #include <plog/Log.h> 
// #include "plog/Initializers/RollingFileInitializer.h"

#include "version.h"
#include "./de_common/helpers/colors.hpp"
#include "./de_common/helpers/helpers.hpp"
#include "./de_common/helpers/shutdown_signal.hpp"
#include "./de_common/helpers/util_rpi.hpp"
#include "./de_common/helpers/getopt_cpp.hpp"
#include "./de_common/de_databus/messages.hpp"
#include "./de_common/de_databus/configFile.hpp"
#include "./de_common/de_databus/localConfigFile.hpp"
#include "./de_common/de_databus/udpClient.hpp"
#include "./de_common/de_databus/de_module.hpp"
#include "./de_common/de_databus/de_facade_base.hpp"
#include "./de_common/de_platform/de_sim_gate.hpp"
#include "./gpio/gpio_driver.hpp"
#include "./gpio/gpio_hw.hpp"
#include "./gpio/gpio_main.hpp"


using namespace de;

#define MESSAGE_FILTER {TYPE_AndruavMessage_Error, \
                        TYPE_AndruavMessage_GPIO_ACTION, \
                        TYPE_AndruavMessage_GPIO_STATUS, \
                        TYPE_AndruavMessage_GPIO_REMOTE_EXECUTE, \
                        TYPE_AndruavMessage_Sync_EventFire, \
                        TYPE_AndruavModule_Location_Info, \
                        TYPE_AndruavMessage_DUMMY}

// This is a timestamp used as instance unique number. if changed then communicator module knows module has restarted.
std::time_t instance_time_stamp;


// DroneEngage Current PartyID read from communicator
std::string  PartyID;
// DroneEngage Current GroupID read from communicator
std::string  GroupID;
std::string  ModuleKey;

de::comm::CModule& cModule= de::comm::CModule::getInstance();
de::gpio::CGPIOMain& cGPIOMain = de::gpio::CGPIOMain::getInstance();
de::gpio::CGPIOParser& cGPIOParser = de::gpio::CGPIOParser::getInstance();

de::CConfigFile& cConfigFile = de::CConfigFile::getInstance();
de::CLocalConfigFile& cLocalConfigFile = de::CLocalConfigFile::getInstance();

/**
 * @brief hardware serial number
 * 
 */
static std::string hardware_serial;


       
void onReceive (const char * message, int len, Json_de jMsg);
void uninit ();


/**
 * @brief display version info
 * 
 */
void _version (void)
{
    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ "Drone-Engage RPI GPIO Switch (RPI-GPIO) Module " << _INFO_CONSOLE_TEXT << "version " << version_string << _NORMAL_CONSOLE_TEXT_ << std::endl;

    #ifdef TEST_MODE_NO_WIRINGPI_LINK
    std::cout << std::endl << _ERROR_CONSOLE_BOLD_TEXT_ "NO GPIO ACCESS --- VIRTUAL CALLS ONLY " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #else
    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ "GPIO Port Access " << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
}


/**
 * @brief display version info
 * 
 */
void _versionOnly (void)
{
    std::cout << version_string << std::endl;
}


/**
 * @brief display help for -h command argument.
 * 
 */
void _usage(void)
{
    _version ();
    std::cout << std::endl << _INFO_CONSOLE_TEXT "Options" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--serial:          display serial number needed for registration" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t                   -s " << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--config:          name and path of configuration file. default [" << configName << "]" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t                   -c ./config.json" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--bconfig:          name and path of configuration file. default [" << localConfigName << "]" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t                   -b ./config.local" << _NORMAL_CONSOLE_TEXT_ << std::ends;
    std::cout << std::endl << _INFO_CONSOLE_TEXT "\t--version:         -v" << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

/**
 * @brief display hardware serial number.
 * 
 */
void _displaySerial (void)
{
    _version ();
    std::cout << std::endl << _INFO_CONSOLE_TEXT "Serial Number: " << _TEXT_BOLD_HIGHTLITED_ << hardware_serial << _NORMAL_CONSOLE_TEXT_ << std::endl;
    
}



void onReceive (const char * message, int len, Json_de jMsg)
{
        
    #ifdef DDEBUG        
        std::cout << _INFO_CONSOLE_TEXT << "RX MSG: :len " << std::to_string(len) << ":" << message <<   _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    try
    {
        cGPIOParser.parseMessage(jMsg, message, len);
    }
    catch(const std::exception& e)
    {
        std::cerr << e.what() << '\n';
    }
}



void initArguments (int argc, char *argv[])
{
    int opt;
    const struct GetOptLong::option options[] = {
        {"config",         true,   0, 'c'},
        {"bconfig",        true,   0, 'b'},
        {"serial",         false,  0, 's'},
        {"version",        false,  0, 'v'},
        {"versiononly",    false,  0, 'o'},
        {"help",           false,  0, 'h'},
        {0, false, 0, 0}
    };
    // adding ':' means there is extra parameter needed
    GetOptLong gopt(argc, argv, "c:b:svoh",
                    options);

    /*
      parse command line options
     */
    while ((opt = gopt.getoption()) != -1) {
        switch (opt) {
        case 'c':
            configName = gopt.optarg;
            break;
        case 'b':
            localConfigName = gopt.optarg;
            break;
        case 'v':
            _version();
            exit(0);
            break;
        case 'o':
            _versionOnly();
            exit(0);
        case 's':
            _displaySerial();
            exit(0);
            break;
        case 'h':
            _usage();
            exit(0);
        default:
            printf("Unknown option '%c'\n", (char)opt);
            exit(1);
        }
    }
}


void initDEModule(int argc, char *argv[])
{
    const Json_de& jsonConfig = cConfigFile.GetConfigJSON();
    CLocalConfigFile& cLocalConfigFile = de::CLocalConfigFile::getInstance();
        
    cModule.defineModule(
        MODULE_CLASS_GPIO,
        jsonConfig["module_id"],
        cLocalConfigFile.getStringField("module_key"),
        version_string,
        Json_de::array(MESSAGE_FILTER)
    );

    cModule.addModuleFeatures(MODULE_FEATURE_GPIO);
    cModule.setHardware(hardware_serial, ENUM_HARDWARE_TYPE::HARDWARE_TYPE_CPU);
    
    cModule.setMessageOnReceive (&onReceive);

    // Phase-3: "gpio" advert (+ "payload" when payload_release is configured)
    cGPIOMain.setupCapabilities(version_string);
    
    
    // 0 = auto-detect: CModule::init() picks 8192 for localhost, 1472 for remote.
    int udp_chunk_size = 0;

    if (validateField(jsonConfig, "s2s_udp_packet_size",Json_de::value_t::string))
    {
        udp_chunk_size = std::stoi(jsonConfig["s2s_udp_packet_size"].get<std::string>());
    }
    else
    {
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "WARNING:" << _INFO_CONSOLE_TEXT << " MISSING FIELD " << _ERROR_CONSOLE_BOLD_TEXT_ << "s2s_udp_packet_size " <<  _INFO_CONSOLE_TEXT << "is missing in config file. Auto-detect mode is used." << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }

    // UDP Server
    cModule.init(jsonConfig["s2s_udp_target_ip"].get<std::string>(),
            std::stoi(jsonConfig["s2s_udp_target_port"].get<std::string>().c_str()),
            jsonConfig["s2s_udp_listening_ip"].get<std::string>() ,
            std::stoi(jsonConfig["s2s_udp_listening_port"].get<std::string>().c_str()),
            udp_chunk_size);
    
}

void initSerial()
{
    ::helpers::CUtil_Rpi::getInstance().get_cpu_serial(hardware_serial);
    hardware_serial.append(get_linux_machine_id());
}




/**
 * initialize components
 **/
void init (int argc, char *argv[]) 
{
    de::shutdown::installHandlers();
    
    instance_time_stamp = std::time(nullptr);
    
    // 1- initialize module
    initArguments (argc, argv);

    // 2- initialize serial
    initSerial();

    // Reading Configuration
    std::cout << std::endl << _SUCCESS_CONSOLE_BOLD_TEXT_ << "=================== " << "STARTING PLUGIN ===================" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    _version();

    std::cout << _LOG_CONSOLE_BOLD_TEXT << std::asctime(std::localtime(&instance_time_stamp)) << instance_time_stamp << _INFO_CONSOLE_BOLD_TEXT<< " seconds since the Epoch" << std::endl;
    
    cConfigFile.initConfigFile (configName.c_str());
    cLocalConfigFile.InitConfigFile (localConfigName.c_str());

    // GL-0209: refuse a sim config on the production build and a
    // non-sim config on de_rpi_gpio_sim, before any hardware is touched
    de::sim::verifyStartup(cConfigFile.GetConfigJSON());

#if !DE_SIM_BUILD
    // GL-0211: the hardware driver registers here; the sim-only "sim"
    // driver registers in main_sim.cpp beside it (GL-0207 factory -
    // one registry per binary).
    de::gpio::CGpioHwFactory::add("wiringpi",
        []() -> de::gpio::CGpioHw* { return &de::gpio::CGpioHwWiringPi::getInstance(); });
    de::gpio::CGPIODriver::getInstance().setHwDriverName("wiringpi");
#endif

    ModuleKey = cLocalConfigFile.getStringField("module_key");
    if (ModuleKey=="")
    {
        
        ModuleKey = std::to_string(get_time_usec());
        cLocalConfigFile.addStringField("module_key",ModuleKey.c_str());
        cLocalConfigFile.apply();
    }

    cGPIOMain.init(ModuleKey);
    
    // should be last
    initDEModule (argc,argv);

    // de_rpi_gpio is a lightweight module; tighten the generic 500MB/20MB-h
    // defaults so a real leak actually trips WARNING/CRITICAL.
    de::comm::CFacade_Base::getInstance().configureMemoryStatus(150, 5);

}


void uninit ()
{

    #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: Unint" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif

    #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: Unint" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    cGPIOMain.uninit();
    cModule.uninit();

    #ifdef DEBUG
    std::cout <<__FILE__ << "." << __FUNCTION__ << " line:" << __LINE__ << "  "  << _LOG_CONSOLE_TEXT << "DEBUG: Unint_after Stop" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
    
    // end program here
	exit(0);
}





int moduleMain (int argc, char *argv[])
{
    #ifdef DDEBUG
        std::cout << _INFO_CONSOLE_BOLD_TEXT << " ========================== D-DEBUG ENABLED =========================="   << _NORMAL_CONSOLE_TEXT_ << std::endl;
    #endif
	
    init (argc, argv);

    // de_common's CModule owns the periodic memory-health heartbeat now
    // (started automatically by cModule.init()); this loop just keeps the
    // process alive while the background threads (scheduler, UDP client) run.
    de::shutdown::waitForRequest();

    uninit();
}


// GL-0209: the production entry point compiles only without
// DE_SIM_BUILD; main_sim.cpp holds main() for de_rpi_gpio_sim and both
// builds share moduleMain().
#if !DE_SIM_BUILD
DE_EXPECT_SIM(false);
int main (int argc, char *argv[])
{
    return moduleMain(argc, argv);
}
#endif
