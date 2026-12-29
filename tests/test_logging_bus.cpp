// The candump -L logger.
#include "minitest.h"
#include <sstream>

#include "udssim/logging_bus.hpp"
#include "udssim/virtual_bus.hpp"

using namespace udssim;

static void test_logging_bus() {
    VirtualBus bus(false);
    ManualClock clk(5000);
    std::ostringstream log;
    LoggingBus lb(bus.connect("tester"), log, clk, "vcan0");
    auto ecu = bus.connect("ecu");
    clk.advance(12);
    lb.send(CanFrame(0x7E0, {0x02, 0x3E, 0x00}));
    clk.advance(3);
    ecu->send(CanFrame(0x7E8, {0x02, 0x7E, 0x00}));
    CanFrame f;
    CHECK(lb.receive(f));
    CHECK(log.str() == "(1700000000.012000) vcan0 7E0#023E00\n(1700000000.015000) vcan0 7E8#027E00\n");
}

int main() {
    RUN(test_logging_bus);
    return TEST_REPORT();
}
