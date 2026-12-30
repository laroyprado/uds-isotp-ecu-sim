// ECU simulator: reading and clearing diagnostic trouble codes.
#include "minitest.h"
#include "uds_rig.hpp"

using namespace udssim;
using namespace rig;
using Status = Response::Status;

static std::vector<uint8_t> B(std::initializer_list<uint8_t> l) { return l; }

static void test_dtc_reading() {
    Rig r(quiet_ecu());
    uint32_t p0217, u0100;
    CHECK(uds::parse_dtc("P0217", p0217));
    CHECK(uds::parse_dtc("U0100", u0100));
    CHECK_EQ(p0217, 0x021700);
    CHECK_EQ(u0100, 0xC10000);
    r.ecu->set_dtc_status(p0217, 0x09);       // testFailed + confirmed
    r.ecu->set_dtc_status(u0100, 0x08);       // confirmed only

    Response n = r.client->read_dtc_count(0x08);
    CHECK(n.data == B({0x59, 0x01, 0xFF, 0x01, 0x00, 0x02}));
    n = r.client->read_dtc_count(0x01);
    CHECK(n.data == B({0x59, 0x01, 0xFF, 0x01, 0x00, 0x01}));

    Response list = r.client->read_dtc_by_status(0x08);
    CHECK(list.data == B({0x59, 0x02, 0xFF, 0x02, 0x17, 0x00, 0x09, 0xC1, 0x00, 0x00, 0x08}));
    auto recs = Client::parse_dtc_records(list);
    CHECK_EQ(recs.size(), 2);
    CHECK(uds::dtc_to_string(recs[0].code) == "P0217-00");
    CHECK(uds::dtc_to_string(recs[1].code) == "U0100-00");

    Response all = r.client->read_supported_dtcs();     // 3 supported, active or not
    CHECK_EQ(Client::parse_dtc_records(all).size(), 3);
    CHECK_EQ(r.client->read_dtc_by_status(0x80).data.size(), 3);   // none has the warning lamp bit

    CHECK_EQ(r.client->request({0x19, 0x01}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    CHECK_EQ(r.client->request({0x19, 0x0A, 0x00}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    CHECK_EQ(r.client->request({0x19, 0x55, 0x00}).nrc, uds::nrc::SubFunctionNotSupported);
    CHECK_EQ(r.client->request({0x19}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
}

static void test_clear_dtc() {
    Rig r(quiet_ecu());
    r.ecu->set_dtc_status(0x021700, 0x09);
    r.ecu->set_dtc_status(0x030000, 0x08);
    Response c = r.client->clear_dtc(0x021700);                // one DTC
    CHECK(c.data == B({0x54}));
    CHECK_EQ(c.pending_count, 1);                              // NVM erase is slow: 80 ms
    CHECK_EQ(r.client->read_dtc_by_status(0xFF).data.size(), 3 + 4);
    CHECK(r.client->clear_dtc().ok());                         // all of them
    CHECK_EQ(r.client->read_dtc_by_status(0xFF).data.size(), 3);
    CHECK_EQ(r.client->clear_dtc(0x123456).nrc, uds::nrc::RequestOutOfRange);
    CHECK_EQ(r.client->request({0x14, 0xFF, 0xFF}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    // the supported list is still there, only the status was cleared
    CHECK_EQ(Client::parse_dtc_records(r.client->read_supported_dtcs()).size(), 3);
}

int main() {
    RUN(test_dtc_reading);
    RUN(test_clear_dtc);
    return TEST_REPORT();
}
