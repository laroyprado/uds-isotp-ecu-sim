// The SocketCAN backend on a virtual CAN interface (Linux, needs vcan0; skipped otherwise).
//   sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
#include <atomic>
#include <cstdio>
#include <thread>

#include "minitest.h"
#include "udssim/client.hpp"
#include "udssim/ecu.hpp"
#include "udssim/socketcan_bus.hpp"

using namespace udssim;

static void test_frames_between_two_sockets(CanBus& a, CanBus& b) {
    CHECK(a.send(CanFrame(0x123, {1, 2, 3})) == SendResult::Ok);
    b.wait(1000);
    CanFrame f;
    CHECK(b.receive(f));
    CHECK_EQ(f.id, 0x123);
    CHECK(!f.extended);
    CHECK_EQ(f.dlc, 3);
    CHECK_EQ(f.data[2], 3);
    CHECK(!a.receive(f));                       // a node does not hear itself

    CHECK(a.send(CanFrame(0x18DAF110, {9, 8, 7, 6, 5, 4, 3, 2}, true)) == SendResult::Ok);
    b.wait(1000);
    CHECK(b.receive(f));
    CHECK(f.extended);
    CHECK_EQ(f.id, 0x18DAF110);
    CHECK_EQ(f.dlc, 8);
    CHECK_EQ(f.data[7], 2);
}

static void test_session_over_vcan(std::unique_ptr<CanBus> ecu_bus, std::unique_ptr<CanBus> tester_bus) {
    SteadyClock clock;
    Ecu ecu(*ecu_bus, clock);
    std::atomic<bool> stop{false};
    std::thread t([&] {
        while (!stop) { ecu.poll(); ecu_bus->wait(1); }
    });
    Client client(*tester_bus, clock);
    CHECK(client.tester_present().ok());
    Response vin = client.read_did({0xF190});
    CHECK(vin.status == Response::Status::Positive);
    CHECK_EQ(vin.data.size(), 20);
    Response big = client.read_did({0x0300});            // 603 bytes: flow control over a real socket
    CHECK(big.status == Response::Status::Positive);
    CHECK_EQ(big.data.size(), 603);
    CHECK(client.session(0x03).ok());
    CHECK(client.unlock().ok());
    Response w = client.write_did(0x0200, {1, 2, 3, 4});
    CHECK(w.status == Response::Status::Positive);
    CHECK_EQ(w.pending_count, 1);
    stop = true;
    t.join();
}

int main() {
    std::unique_ptr<CanBus> a, b, c, d;
    try {
        a = open_socketcan("vcan0");
        b = open_socketcan("vcan0");
        c = open_socketcan("vcan0");
        d = open_socketcan("vcan0");
    } catch (const std::exception& e) {
        std::printf("skipped: %s\n", e.what());
        return 77;
    }
    std::puts("  frames between two sockets");
    test_frames_between_two_sockets(*a, *b);
    std::puts("  diagnostic session over vcan0");
    test_session_over_vcan(std::move(c), std::move(d));
    return TEST_REPORT();
}
