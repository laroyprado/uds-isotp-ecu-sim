// ECU simulator: data identifiers (read, write, multi-frame answers) and the periodic signal frames.
#include "minitest.h"
#include "uds_rig.hpp"

using namespace udssim;
using namespace rig;
using Status = Response::Status;

static std::vector<uint8_t> B(std::initializer_list<uint8_t> l) { return l; }

static void test_read_did() {
    Rig r(quiet_ecu());
    Response vin = r.client->read_did({0xF190});
    CHECK(vin.status == Status::Positive);
    CHECK_EQ(vin.data.size(), 3 + 17);
    CHECK(std::string(vin.data.begin() + 3, vin.data.end()) == "UDSSIM00000000001");
    Response two = r.client->read_did({0xF189, 0xF187});
    CHECK(two.status == Status::Positive);
    CHECK_EQ(two.data[0], 0x62);
    CHECK_EQ(two.data[1], 0xF1); CHECK_EQ(two.data[2], 0x89);
    CHECK_EQ(two.data.size(), 1 + 2 + 5 + 2 + 12);
    CHECK_EQ(r.client->read_did({0x9999}).nrc, uds::nrc::RequestOutOfRange);
    CHECK_EQ(r.client->read_did({0xF190, 0x9999}).nrc, uds::nrc::RequestOutOfRange);
    CHECK_EQ(r.client->request({0x22}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    CHECK_EQ(r.client->request({0x22, 0xF1}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    // the active session identifier follows the session
    r.client->session(0x03);
    Response s = r.client->read_did({0xF186});
    CHECK(s.data == B({0x62, 0xF1, 0x86, 0x03}));
}

static void test_read_did_multi_frame() {
    Rig r(quiet_ecu());
    Response big = r.client->read_did({0x0300});       // 600 bytes
    CHECK(big.status == Status::Positive);
    CHECK_EQ(big.data.size(), 3 + 600);
    for (size_t i = 0; i < 600; i += 97) CHECK_EQ(big.data[3 + i], static_cast<uint8_t>(i * 7 + 3));
    // two big ones in one request: 1 + 2 * (2 + 600) bytes, still below 4095
    Response two = r.client->read_did({0x0300, 0x0300});
    CHECK_EQ(two.data.size(), 1 + 2 * 602);
    // the tester can ask for flow control parameters too
    ClientConfig cc; cc.block_size = 3; cc.st_min = 2;
    Rig r2(quiet_ecu(), cc);
    Response slow = r2.client->read_did({0x0300});
    CHECK(slow.status == Status::Positive);
    CHECK(slow.elapsed_ms >= 58 * 2);                    // 86 CFs in blocks of 3: 58 gaps of 2 ms
    CHECK(slow.data == big.data);
}

static void test_response_too_long() {
    Rig r(quiet_ecu());
    std::vector<uint16_t> many(8, 0x0300);              // 8 * 602 = 4816 bytes
    Response x = r.client->read_did(many);
    CHECK(x.status == Status::Negative);
    CHECK_EQ(x.nrc, uds::nrc::ResponseTooLong);
}

static void test_signals_as_dids() {
    Rig r(quiet_ecu());
    r.ecu->override_signal("engine_rpm", 2500.0);
    r.ecu->override_signal("coolant_temp", 90.0);
    Response a = r.client->read_did({0x0100, 0x0101});
    CHECK(a.status == Status::Positive);
    // raw rpm = 2500 / 0.25 = 10000 = 0x2710, big endian; raw coolant = 90 + 40 = 130 = 0x82
    CHECK(a.data == B({0x62, 0x01, 0x00, 0x27, 0x10, 0x01, 0x01, 0x82}));
}

static void test_write_did() {
    Rig r(quiet_ecu());
    CHECK_EQ(r.client->write_did(0x0200, {1, 2, 3, 4}).nrc, uds::nrc::ServiceNotSupportedInActiveSession);
    r.client->session(0x03);
    CHECK_EQ(r.client->write_did(0x0200, {1, 2, 3, 4}).nrc, uds::nrc::SecurityAccessDenied);
    CHECK(r.client->unlock().ok());
    CHECK_EQ(r.client->write_did(0x0200, {1, 2, 3}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    CHECK_EQ(r.client->write_did(0xF190, {1}).nrc, uds::nrc::RequestOutOfRange);        // read-only
    CHECK_EQ(r.client->write_did(0x7777, {1}).nrc, uds::nrc::RequestOutOfRange);        // unknown
    CHECK_EQ(r.client->request({0x2E, 0x02}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    Response w = r.client->write_did(0x0200, {0xDE, 0xAD, 0xBE, 0xEF});
    CHECK(w.data == B({0x6E, 0x02, 0x00}));
    CHECK_EQ(w.pending_count, 1);                              // flash write takes 120 ms: "response pending" first
    CHECK(w.elapsed_ms >= 120);
    CHECK(r.client->read_did({0x0200}).data == B({0x62, 0x02, 0x00, 0xDE, 0xAD, 0xBE, 0xEF}));
}

static void test_write_without_pending_when_fast() {
    EcuConfig c = quiet_ecu();
    c.nvm_write_ms = 10;
    Rig r(c);
    r.client->session(0x03);
    r.client->unlock();
    Response w = r.client->write_did(0x0200, {9, 9, 9, 9});
    CHECK(w.status == Status::Positive);
    CHECK_EQ(w.pending_count, 0);
}

static void test_protected_did() {
    Rig r(quiet_ecu());
    CHECK_EQ(r.client->read_did({0x0301}).nrc, uds::nrc::SecurityAccessDenied);
    r.client->session(0x03);
    r.client->unlock();
    CHECK(r.client->read_did({0x0301}).data == B({0x62, 0x03, 0x01, 0xC0, 0xFF, 0xEE, 0x01}));
}

static void test_periodic_signal_frames() {
    Rig r;                                // default config: 100 ms period
    r.world.run(1050);
    CanFrame f;
    int rpm = 0, cool = 0, speed = 0;
    while (r.sniffer->receive(f)) {
        if (f.id == 0x100) { rpm++; CHECK_EQ(f.dlc, 2); }
        if (f.id == 0x101) { cool++; CHECK_EQ(f.dlc, 1); }
        if (f.id == 0x102) speed++;
    }
    CHECK_EQ(rpm, 10); CHECK_EQ(cool, 10); CHECK_EQ(speed, 10);
    r.ecu->override_signal("engine_rpm", 1000.0);
    r.world.run(110);
    int seen = 0;
    while (r.sniffer->receive(f)) if (f.id == 0x100) { seen++; CHECK_EQ(f.data[0], 0xA0); CHECK_EQ(f.data[1], 0x0F); }   // 4000 = 0x0FA0
    CHECK(seen >= 1);
}

int main() {
    RUN(test_read_did);
    RUN(test_read_did_multi_frame);
    RUN(test_response_too_long);
    RUN(test_signals_as_dids);
    RUN(test_write_did);
    RUN(test_write_without_pending_when_fast);
    RUN(test_protected_did);
    RUN(test_periodic_signal_frames);
    return TEST_REPORT();
}
