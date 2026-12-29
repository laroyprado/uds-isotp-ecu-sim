// Fault injector: drop, duplicate, delay and corrupt frames on the sending side.
#include "minitest.h"
#include "udssim/fault_injector.hpp"
#include "udssim/virtual_bus.hpp"

using namespace udssim;

static void test_fault_drop_skip_count() {
    VirtualBus bus(false);
    ManualClock clk;
    FaultInjector fi(bus.connect("tx"), clk);
    auto rx = bus.connect("rx");
    FaultRule r;
    r.match = match_id(0x10);
    r.skip = 1; r.count = 2;                // pass the first, drop the next two, pass the rest
    size_t idx = fi.add_rule(r);
    for (uint8_t i = 0; i < 5; i++) fi.send(CanFrame(0x10, {i}));
    fi.send(CanFrame(0x11, {99}));          // other ids are not affected
    CanFrame f;
    std::string got;
    while (rx->receive(f)) got += std::to_string(f.data[0]) + ",";
    CHECK(got == "0,3,4,99,");
    CHECK_EQ(fi.rule(idx).applied, 2);
}

static void test_fault_duplicate_and_corrupt() {
    VirtualBus bus(false);
    ManualClock clk;
    FaultInjector fi(bus.connect("tx"), clk);
    auto rx = bus.connect("rx");
    FaultRule d; d.match = match_id(1); d.action = FaultRule::Action::Duplicate;
    FaultRule c; c.match = match_id(2); c.action = FaultRule::Action::Corrupt; c.corrupt_index = 1; c.corrupt_mask = 0x0F;
    fi.add_rule(d); fi.add_rule(c);
    fi.send(CanFrame(1, {5}));
    fi.send(CanFrame(2, {0xA0, 0xF0}));
    CanFrame f;
    CHECK(rx->receive(f)); CHECK(rx->receive(f)); CHECK_EQ(f.id, 1);
    CHECK(rx->receive(f)); CHECK_EQ(f.id, 2); CHECK_EQ(f.data[0], 0xA0); CHECK_EQ(f.data[1], 0xFF);
    CHECK(!rx->receive(f));
}

static void test_fault_delay_keeps_order_by_due_time() {
    VirtualBus bus(false);
    ManualClock clk;
    FaultInjector fi(bus.connect("tx"), clk);
    auto rx = bus.connect("rx");
    FaultRule r; r.match = match_id(1); r.action = FaultRule::Action::Delay; r.delay_ms = 50; r.count = 1;
    FaultRule r2 = r; r2.delay_ms = 20;     // sees only the frames the first rule did not take
    fi.add_rule(r); fi.add_rule(r2);
    fi.send(CanFrame(1, {1}));              // due at +50
    fi.send(CanFrame(1, {2}));              // due at +20
    CanFrame f;
    CHECK(!rx->receive(f));
    clk.advance(25); fi.receive(f);         // any bus call flushes what is due
    CHECK(rx->receive(f)); CHECK_EQ(f.data[0], 2);
    CHECK(!rx->receive(f));
    clk.advance(30); fi.receive(f);
    CHECK(rx->receive(f)); CHECK_EQ(f.data[0], 1);
}

static void test_isotp_matcher() {
    auto fc = match_isotp(0x7E0, 3);
    CHECK(fc(CanFrame(0x7E0, {0x30, 0, 0})));
    CHECK(!fc(CanFrame(0x7E0, {0x21, 0, 0})));
    CHECK(!fc(CanFrame(0x7E8, {0x30, 0, 0})));
    CHECK(match_isotp(0, 1)(CanFrame(0x5, {0x10, 9})));
    CHECK(!fc(CanFrame(0x7E0, {})));
}

int main() {
    RUN(test_fault_drop_skip_count);
    RUN(test_fault_duplicate_and_corrupt);
    RUN(test_fault_delay_keeps_order_by_due_time);
    RUN(test_isotp_matcher);
    return TEST_REPORT();
}
