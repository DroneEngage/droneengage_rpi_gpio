# droneengage_rpi_gpio — overview

DroneEngage RPi GPIO module (`de_rpi_gpio`). Controls Raspberry Pi GPIO
ports as on/off outputs (LEDs, buzzer, motors, etc.) from the
DroneEngage bus. C++17, WiringPi. See parent `../AGENTS.md` for
workspace architecture, `de_common` vendoring, and config conventions.

## Build

    ./build.sh                          # DEBUG (needs wiringPi)
    ./build.sh DE_SIM_BUILD=ON          # DEBUG + bin/de_rpi_gpio_sim (non-Pi hosts)
    ./build_release.sh                  # RELEASE
    ./build_ddebug.sh                   # DEBUG + DDEBUG + DE_SIM_BUILD

Out-of-source in `build/`. Binaries: `bin/de_rpi_gpio`,
`bin/de_rpi_gpio_sim`, `bin/de_rpi_gpio.so`.

### CMake options

- `DDEBUG` — detailed debug.
- `DE_SIM_BUILD` — also build `de_rpi_gpio_sim`, the sim-mode binary
  (GL-0209). On a host with no wiringPi a plain build fails at
  configure; `DE_SIM_BUILD=ON` builds the sim target only (GL-0211).
- `TEST_MODE_NO_WIRINGPI_LINK` — **test flag, not a build option**:
  stays only for the pin-mode constants in `gpio_driver.hpp` and the
  `src/gpio/test/` unit-test Makefile. Do not pass it to cmake.

Version is hard-coded (`1.4.1`), no `.version` auto-increment.

### Tests

    make -C src/gpio/test run           # capability adverts + release pulse, no WiringPi

### Dependencies

Threads, WiringPi (production target only; `de_rpi_gpio_sim` never
links it).

## Config

- `de_rpi_gpio.config.module.json` — module config (WebClient UI).
- `de_rpi_gpio.config.module2nd.json` — alternate config.
- `de_rpi_gpio.config.local` — instance identity.

## Source layout

`src/` — `main.cpp`, `gpio/` (parser + GPIO logic, e.g.
`gpio_parser.cpp`), `de_common/` (vendored), `3rdparty/`, `defines.hpp`,
`global.hpp`, `version.h`. `resources/` — logos/assets. `examples/` —
usage examples.
