# Makefile for de_rpi_gpio capability unit tests (TASK-P3-05) - no WiringPi,
# no bus. Run: make -C src/gpio/test run

CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -O2 -g -DTEST_MODE_NO_WIRINGPI_LINK
INCLUDES = -I.. -I../../de_common

CAP_SOURCES = ../../de_common/de_databus/cap_schema.cpp

TESTS = test_gpio_caps test_gpio_events test_gpio_idem test_gpio_interlock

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

run: all
	@fail=0; \
	for t in $(TESTS); do \
		echo "=== $$t ==="; ./$$t || fail=1; \
	done; \
	exit $$fail

test: run

clean:
	rm -f $(TESTS)
