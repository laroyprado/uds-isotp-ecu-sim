// ECU simulator: security access (seed and key, wrong keys, lock-out time).
#include "minitest.h"
#include "uds_rig.hpp"

using namespace udssim;
using namespace rig;
using Status = Response::Status;

static std::vector<uint8_t> B(std::initializer_list<uint8_t> l) { return l; }

static void test_security_access_sequence() {
    Rig r(quiet_ecu());
    CHECK_EQ(r.client->request({0x27, 0x01}).nrc, uds::nrc::ServiceNotSupportedInActiveSession);   // default session
    r.client->session(0x03);
    Response seed = r.client->request({0x27, 0x01});
    CHECK(seed.status == Status::Positive);
    CHECK_EQ(seed.data.size(), 6);
    uint32_t s = seed.data[2] << 24 | seed.data[3] << 16 | seed.data[4] << 8 | seed.data[5];
    CHECK(s != 0);
    uint32_t key = uds::compute_key(s);
    Response ok = r.client->request({0x27, 0x02, (uint8_t)(key >> 24), (uint8_t)(key >> 16), (uint8_t)(key >> 8), (uint8_t)key});
    CHECK(ok.data == B({0x67, 0x02}));
    CHECK(r.ecu->unlocked());
    Response again = r.client->request({0x27, 0x01});             // already unlocked: seed of zeros
    CHECK(again.data == B({0x67, 0x01, 0, 0, 0, 0}));
    // the seed changes from one request to the next after a relock
    r.client->session(0x01); r.client->session(0x03);
    Response seed2 = r.client->request({0x27, 0x01});
    CHECK(seed2.data != seed.data);
}

static void test_security_access_errors() {
    EcuConfig c = quiet_ecu();
    c.security_delay_ms = 2000;
    Rig r(c);
    r.client->session(0x03);
    CHECK_EQ(r.client->request({0x27, 0x02, 1, 2, 3, 4}).nrc, uds::nrc::RequestSequenceError);   // key without a seed
    CHECK_EQ(r.client->request({0x27, 0x03}).nrc, uds::nrc::SubFunctionNotSupported);            // level 2 is not implemented
    CHECK_EQ(r.client->request({0x27}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    CHECK_EQ(r.client->request({0x27, 0x01, 0x00}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    r.client->request({0x27, 0x01});
    CHECK_EQ(r.client->request({0x27, 0x02, 1, 2}).nrc, uds::nrc::IncorrectMessageLengthOrInvalidFormat);
    // three wrong keys: invalidKey, invalidKey, exceededNumberOfAttempts, then the delay
    for (int i = 0; i < 2; i++) {
        r.client->request({0x27, 0x01});
        CHECK_EQ(r.client->request({0x27, 0x02, 0, 0, 0, 0}).nrc, uds::nrc::InvalidKey);
    }
    r.client->request({0x27, 0x01});
    CHECK_EQ(r.client->request({0x27, 0x02, 0, 0, 0, 0}).nrc, uds::nrc::ExceededNumberOfAttempts);
    CHECK_EQ(r.client->request({0x27, 0x01}).nrc, uds::nrc::RequiredTimeDelayNotExpired);
    r.client->tester_present();
    r.world.run(1000);
    r.client->tester_present();
    CHECK_EQ(r.client->request({0x27, 0x01}).nrc, uds::nrc::RequiredTimeDelayNotExpired);
    r.world.run(1100);
    r.client->tester_present();
    CHECK(r.client->unlock().ok());                            // the lock-out is over
    CHECK(r.ecu->unlocked());
}

int main() {
    RUN(test_security_access_sequence);
    RUN(test_security_access_errors);
    return TEST_REPORT();
}
