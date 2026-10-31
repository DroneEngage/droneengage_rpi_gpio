# AGENTS.md — droneengage_rpi_gpio

DroneEngage RPi GPIO module (`de_rpi_gpio`). Controls Raspberry Pi GPIO
ports as on/off outputs (LEDs, buzzer, motors) from the DroneEngage bus.
C++17, WiringPi.

## Quickstart

    ./build.sh                 # DEBUG -> bin/de_rpi_gpio
    ./build_ddebug.sh          # DEBUG + TEST_MODE_NO_WIRINGPI_LINK (non-Pi hosts)

## Index — `.agents/wiki/`

| File | What it covers |
|---|---|
| [`agents_overview.md`](.agents/wiki/agents_overview.md) | build/CMake options, non-Pi simulation mode, tests, config, source layout |

See `../AGENTS.md` for the workspace architecture, `de_common` vendoring
and config conventions.
