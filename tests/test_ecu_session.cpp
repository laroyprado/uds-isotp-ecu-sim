// ECU simulator: sessions, tester present, S3 timer, reset, functional addressing and 'response pending'.
#include "minitest.h"
#include "uds_rig.hpp"

using namespace udssim;
using namespace rig;
using Status = Response::Status;

static std::vector<uint8_t> B(std::initializer_list<uint8_t> l) { return l; }

static void test_tester_present_and_unknown_service() {
    Rig r(quiet_ecu());
    Response a = r.client->tester_present();
    CHECK(a.status == Status::Positive);
    CHECK(a.data == B({0x7E, 0x00}));
    Response b = r.client->request({0x3E, 0x05});
    CHECK(b.status == Status::Negative);
    CHECK_EQ(b.nrc, uds::nrc::SubFunctionNotSupported);
    Response c = r.client->request({0x3E});
    CHECK_EQ(c.nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    Response d = r.client->request({0x85, 0x01});              // ControlDTCSetting: not implemented
    CHECK(d.status == Status::Negative);
    CHECK_EQ(d.nrc, uds::nrc::ServiceNotSupported);
    CHECK(r.client->tester_present(true).status == Status::NoReply);   // suppress positive response
}

static void test_session_control() {
    Rig r(quiet_ecu());
    CHECK(r.ecu->session() == uds::Session::Default);
    Response a = r.client->session(0x03);
    CHECK(a.status == Status::Positive);
    CHECK(a.data == B({0x50, 0x03, 0x00, 0x32, 0x01, 0xF4}));  // P2 = 50 ms, P2* = 5000 ms in units of 10 ms
    CHECK(r.ecu->session() == uds::Session::Extended);
    CHECK(r.client->session(0x02).ok());
    CHECK(r.ecu->session() == uds::Session::Programming);
    CHECK_EQ(r.client->session(0x04).nrc, uds::nrc::SubFunctionNotSupported);
    CHECK_EQ(r.client->request({0x10}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    CHECK_EQ(r.client->request({0x10, 0x01, 0x00}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    CHECK(r.client->session(0x01).ok());
    CHECK(r.ecu->session() == uds::Session::Default);
    CHECK(r.client->session(0x03, true).status == Status::NoReply);
    CHECK(r.ecu->session() == uds::Session::Extended);           // it did change, just silently
}

static void test_s3_timeout_returns_to_default_session() {
    EcuConfig c = quiet_ecu();
    Rig r(c);
    r.client->session(0x03);
    r.world.run(4900);
    CHECK(r.ecu->session() == uds::Session::Extended);
    CHECK(r.client->tester_present().ok());                       // restarts S3
    r.world.run(4900);
    CHECK(r.ecu->session() == uds::Session::Extended);
    r.world.run(200);
    CHECK(r.ecu->session() == uds::Session::Default);
    // and it is locked again
    r.client->session(0x03);
    CHECK(r.client->unlock().ok());
    CHECK(r.ecu->unlocked());
    r.world.run(5100);
    CHECK(!r.ecu->unlocked());
}

static void test_ecu_reset() {
    Rig r(quiet_ecu());
    r.client->session(0x03);
    r.client->unlock();
    r.ecu->set_dtc_status(0x021700, 0x09);
    Response a = r.client->ecu_reset(0x01);
    CHECK(a.data == B({0x51, 0x01}));
    CHECK_EQ(r.ecu->reset_count(), 0);                         // happens after the answer
    r.world.run(100);
    CHECK_EQ(r.ecu->reset_count(), 1);
    CHECK(r.ecu->session() == uds::Session::Default);
    CHECK(!r.ecu->unlocked());
    CHECK_EQ(r.ecu->dtcs()[0].status, 0x09);                   // DTC memory is non volatile
    CHECK_EQ(r.client->ecu_reset(0x04).nrc, uds::nrc::SubFunctionNotSupported);
    CHECK_EQ(r.client->request({0x11}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
}

static void test_functional_addressing() {
    Rig r(quiet_ecu());
    Response a = r.client->request_functional({0x3E, 0x00});
    CHECK(a.status == Status::Positive);
    CHECK(a.data == B({0x7E, 0x00}));
    CHECK(r.client->request_functional({0x22, 0xF1, 0x90}).status == Status::Positive);
    // services that are not supported stay quiet on functional addressing
    CHECK(r.client->request_functional({0x85, 0x01}).status == Status::Timeout);
    CHECK(r.client->request_functional({0x3E, 0x05}).status == Status::Timeout);
    CHECK_EQ(r.client->request_functional({0x22, 0xF1, 0xF1}).status == Status::Timeout, 1);   // out of range: quiet
    // but a length error is still answered
    Response len = r.client->request_functional({0x3E});
    CHECK(len.status == Status::Negative);
    CHECK_EQ(len.nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    // multi-frame requests make no sense functionally
    CHECK(r.client->request_functional({1, 2, 3, 4, 5, 6, 7, 8}).status == Status::TransportError);
    // a functional request does not touch the tester's physical link; physical still works
    CHECK(r.client->tester_present().ok());
}

static void test_busy_while_pending() {
    Rig r(quiet_ecu());
    r.client->session(0x03);
    r.client->unlock();
    // start a slow write by hand and ask something else while the ECU is busy with it
    std::vector<uint8_t> w{0x2E, 0x02, 0x00, 1, 2, 3, 4};
    ClientConfig quick; quick.p2_client_ms = 20; quick.max_pending = 0;
    Client other(*r.tester_bus_owner, r.world.clock, quick, r.world.idle());
    Response first = other.request(w);                          // gives up at the first 0x78
    CHECK(first.status == Status::Timeout);
    CHECK(r.ecu->response_pending());
    Response busy = r.client->tester_present();
    CHECK(busy.status == Status::Negative);
    CHECK_EQ(busy.nrc, uds::nrc::BusyRepeatRequest);
    r.world.run(200);
    CHECK(!r.ecu->response_pending());
    CHECK(r.client->tester_present().ok());
    CHECK(r.client->read_did({0x0200}).data == B({0x62, 0x02, 0x00, 1, 2, 3, 4}));   // the write did finish
}

static void test_response_pending_is_repeated() {
    EcuConfig c = quiet_ecu();
    c.nvm_write_ms = 1500;
    c.p2star_ms = 500;                    // a new 0x78 every 400 ms
    Rig r(c);
    r.client->session(0x03);
    r.client->unlock();
    Response w = r.client->write_did(0x0200, {1, 1, 1, 1});
    CHECK(w.status == Status::Positive);
    CHECK_EQ(w.pending_count, 4);         // at 0, 400, 800 and 1200 ms
}

int main() {
    RUN(test_tester_present_and_unknown_service);
    RUN(test_session_control);
    RUN(test_s3_timeout_returns_to_default_session);
    RUN(test_ecu_reset);
    RUN(test_functional_addressing);
    RUN(test_busy_while_pending);
    RUN(test_response_pending_is_repeated);
    return TEST_REPORT();
}
