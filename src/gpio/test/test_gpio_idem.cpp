/**
 * @file test_gpio_idem.cpp
 * @brief D16 (MP-0443): the persisted actuation-result cache - an
 *        actuation invoke, then a module restart, then a resend of the
 *        same id must not run the action again. Pure store logic, no
 *        WiringPi, no bus.
 */

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unistd.h>

#include "../gpio_idem.hpp"

using namespace de::gpio;

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::cerr << "FAIL: " << msg << std::endl; ++failures; } } while(0)

int main ()
{
    const std::string dir = std::filesystem::temp_directory_path() /
                            ("gpio_idem_" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    const std::string path = dir + "/de_gpio_invoke_cache.json";

    // first instance: an actuation invoke runs and is recorded
    CGpioActuationCache c1;
    c1.load(path);
    CHECK(c1.find("run1:m1:3") == std::nullopt, "fresh store misses an unknown id");

    int actuations = 0;
    const std::string invoke_id = "run1:m1:3";
    if (!c1.find(invoke_id).has_value())
    {
        ++actuations;                       // the pin pulses here
        c1.record(invoke_id, {{"released", true}, {"bay", "b1"}});
    }
    CHECK(actuations == 1, "first invoke actuates once");
    CHECK(c1.find(invoke_id)->at("released") == true, "recorded result is found");

    // a resend in the same process replays without actuating
    if (!c1.find(invoke_id).has_value()) ++actuations;
    CHECK(actuations == 1, "same-process resend does not actuate");

    // module restart: a fresh instance loads the same file; the resend
    // replays the persisted result instead of actuating a second time
    {
        CGpioActuationCache c2;
        c2.load(path);
        CHECK(c2.size() == 1, "store survives the restart");
        if (!c2.find(invoke_id).has_value()) ++actuations;
        CHECK(actuations == 1, "post-restart resend does not actuate");
        CHECK(c2.find(invoke_id)->at("bay") == "b1",
              "persisted result keeps its payload");
    }

    // the FIFO bound: the newest 64 ids are kept, the oldest drop out
    {
        CGpioActuationCache c3;
        c3.load(path);
        for (size_t i = 0; i < GPIO_IDEM_MAX + 5; ++i)
            c3.record("bulk:" + std::to_string(i), {{"n", (int) i}});
        CHECK(c3.size() == GPIO_IDEM_MAX, "store is bounded at 64");
        CHECK(c3.find("bulk:0") == std::nullopt, "oldest entry is evicted");
        CHECK(c3.find("bulk:" + std::to_string(GPIO_IDEM_MAX + 4)).has_value(),
              "newest entry is kept");
        // our first id was pushed out too - its file rewrite keeps the bound
        CGpioActuationCache c4;
        c4.load(path);
        CHECK(c4.size() == GPIO_IDEM_MAX, "persisted file stays bounded");
    }

    // a missing file loads empty; a corrupt file also loads empty
    {
        CGpioActuationCache c5;
        c5.load(dir + "/no_such_file.json");
        CHECK(c5.size() == 0, "missing file loads empty");

        std::ofstream(path) << "{ not json {{{";
        CGpioActuationCache c6;
        c6.load(path);
        CHECK(c6.size() == 0, "corrupt file loads empty");
    }

    std::filesystem::remove_all(dir);

    if (failures == 0) std::cout << "all tests passed" << std::endl;
    else               std::cout << failures << " test(s) failed" << std::endl;
    return failures == 0 ? 0 : 1;
}
