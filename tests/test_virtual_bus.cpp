// CAN frame text and the in-memory virtual bus.
#include "minitest.h"
#include <thread>

#include "udssim/clock.hpp"
#include "udssim/virtual_bus.hpp"

using namespace udssim;

static void test_frame_text() {
    CHECK(to_candump_text(CanFrame(0x7E0, {0x03, 0x22, 0xF1, 0x90})) == "7E0#0322F190");
    CHECK(to_candump_text(CanFrame(0x18DAF110, {0x01}, true)) == "18DAF110#01");
    CHECK(to_candump_text(CanFrame(0x123, {})) == "123#");
    CanFrame f(0x1, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10});   // longer than a classic frame: cut to 8
    CHECK_EQ(f.dlc, 8);
}

static void test_broadcast_but_not_to_self() {
    VirtualBus bus(false);
    auto a = bus.connect("a"), b = bus.connect("b"), c = bus.connect("c");
    CHECK(a->send(CanFrame(0x100, {1, 2})) == SendResult::Ok);
    CanFrame f;
    CHECK(!a->receive(f));
    CHECK(b->receive(f));
    CHECK_EQ(f.id, 0x100);
    CHECK_EQ(f.dlc, 2);
    CHECK_EQ(f.data[1], 2);
    CHECK(c->receive(f));
    CHECK(!b->receive(f));
    CHECK_EQ(bus.frames_on_bus(), 1);
}

static void test_order_is_kept() {
    VirtualBus bus(false);
    auto a = bus.connect("a"), b = bus.connect("b");
    for (uint8_t i = 0; i < 20; i++) a->send(CanFrame(0x200, {i}));
    CanFrame f;
    for (uint8_t i = 0; i < 20; i++) { CHECK(b->receive(f)); CHECK_EQ(f.data[0], i); }
}

static void test_overflow_drops_oldest() {
    VirtualBus bus(false, 4);
    auto a = bus.connect("a"), b = bus.connect("b");
    for (uint8_t i = 0; i < 6; i++) a->send(CanFrame(0x1, {i}));
    CHECK_EQ(bus.dropped_on_overflow(), 2);
    CanFrame f;
    CHECK(b->receive(f));
    CHECK_EQ(f.data[0], 2);                 // 0 and 1 were discarded
}

static void test_disconnected_endpoint_is_forgotten() {
    VirtualBus bus(false);
    auto a = bus.connect("a");
    { auto b = bus.connect("b"); }
    a->send(CanFrame(0x1, {1}));            // must not touch the destroyed endpoint
    CHECK_EQ(bus.frames_on_bus(), 1);
}

static void test_tap() {
    VirtualBus bus(false);
    auto a = bus.connect("ecu"), b = bus.connect("tester");
    std::string seen;
    bus.set_tap([&](const CanFrame& f, const std::string& from) { seen += from + ":" + to_candump_text(f) + ";"; });
    a->send(CanFrame(0x7E8, {0x01, 0x7E}));
    b->send(CanFrame(0x7E0, {0x01, 0x3E}));
    CHECK(seen == "ecu:7E8#017E;tester:7E0#013E;");
}

static void test_wait_wakes_up_on_frame() {
    VirtualBus bus(true);
    auto a = bus.connect("a"), b = bus.connect("b");
    std::thread t([&] { std::this_thread::sleep_for(std::chrono::milliseconds(30)); a->send(CanFrame(0x1, {7})); });
    SteadyClock clk;
    uint32_t t0 = clk.now_ms();
    b->wait(2000);
    CHECK(clk.now_ms() - t0 < 1500);
    CanFrame f;
    CHECK(b->receive(f));
    t.join();
    t0 = clk.now_ms();
    b->wait(40);                            // nothing arrives: returns after the timeout
    CHECK(clk.now_ms() - t0 >= 30);
}

int main() {
    RUN(test_frame_text);
    RUN(test_broadcast_but_not_to_self);
    RUN(test_order_is_kept);
    RUN(test_overflow_drops_oldest);
    RUN(test_disconnected_endpoint_is_forgotten);
    RUN(test_tap);
    RUN(test_wait_wakes_up_on_frame);
    return TEST_REPORT();
}
