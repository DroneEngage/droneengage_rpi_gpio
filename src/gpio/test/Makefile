# Makefile for de_rpi_gpio capability unit tests (TASK-P3-05) - no WiringPi,
# no bus. Run: make -C src/gpio/test run

CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -O2 -g -DTEST_MODE_NO_WIRINGPI_LINK
INCLUDES = -I.. -I../../de_common

CAP_SOURCES = ../../de_common/de_databus/cap_schema.cpp

# DE-0204/DE-0182: test_gpio_invoke drives the real CGPIOMain, so it links
# the production objects the pure helper tests do not need. GL-0211: the
# driver selects its hardware backend through the driver factory; under
# TEST_MODE_NO_WIRINGPI_LINK that is the "sim" backend in gpio_sim.cpp.
INVOKE_SOURCES = ../gpio_main.cpp ../gpio_driver.cpp ../gpio_facade.cpp \
	../gpio_parser.cpp ../gpio_sim.cpp \
	../../de_common/de_databus/cap_schema.cpp \
	../../de_common/de_databus/configFile.cpp \
	../../de_common/de_databus/localConfigFile.cpp \
	../../de_common/de_databus/de_module.cpp \
	../../de_common/de_databus/de_facade_base.cpp \
	../../de_common/de_databus/de_message_parser_base.cpp \
	../../de_common/de_databus/de_cpu_monitor.cpp \
	../../de_common/de_databus/de_cpu_aggregator.cpp \
	../../de_common/de_databus/de_module_health.cpp \
	../../de_common/de_databus/udpClient.cpp \
	../../de_common/de_databus/unixDgramClient.cpp \
	../../de_common/helpers/helpers.cpp

# GL-0212: test_gpio_sim is the sim build (-DDE_SIM_BUILD=1) of the driver,
# the sim driver and the de_common truth writer.
SIM_SOURCES = ../gpio_driver.cpp ../gpio_sim.cpp \
	../../de_common/de_sim/de_truth_writer.cpp \
	../../de_common/de_sim/de_sim_context.cpp \
	../../de_common/de_databus/configFile.cpp \
	../../de_common/de_databus/localConfigFile.cpp \
	../../de_common/helpers/helpers.cpp

TESTS = test_gpio_caps test_gpio_events test_gpio_idem test_gpio_interlock test_gpio_invoke test_gpio_sim

.PHONY: all clean run test

all: $(TESTS)

test_gpio_caps: test_gpio_caps.cpp ../gpio_caps.hpp $(CAP_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $< $(CAP_SOURCES) -lpthread

test_gpio_events: test_gpio_events.cpp ../gpio_events.hpp ../gpio_caps.hpp $(CAP_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $< $(CAP_SOURCES) -lpthread

test_gpio_idem: test_gpio_idem.cpp ../gpio_idem.hpp $(CAP_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $< $(CAP_SOURCES) -lpthread

test_gpio_interlock: test_gpio_interlock.cpp ../gpio_interlock.hpp $(CAP_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $< $(CAP_SOURCES) -lpthread

test_gpio_invoke: test_gpio_invoke.cpp ../gpio_main.hpp $(INVOKE_SOURCES)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $@ $< $(INVOKE_SOURCES) -lpthread

test_gpio_sim: test_gpio_sim.cpp ../gpio_sim.hpp $(SIM_SOURCES)
	$(CXX) $(CXXFLAGS) -DDE_SIM_BUILD=1 $(INCLUDES) -o $@ $< $(SIM_SOURCES) -lpthread

run: all
	@fail=0; \
	for t in $(TESTS); do \
		echo "=== $$t ==="; ./$$t || fail=1; \
	done; \
	exit $$fail

test: run

clean:
	rm -f $(TESTS)
