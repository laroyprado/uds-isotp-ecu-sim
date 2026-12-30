// Client <-> ECU over ISO-TP with damaged buses: lost, duplicated, delayed and corrupted frames,
// missing flow control, STmin violations. Everything runs on simulated time, without hardware.
#include "minitest.h"
#include "uds_rig.hpp"

using namespace udssim;
using namespace rig;
using Status = Response::Status;

// a request long enough to need several frames: 10 DIDs = 21 bytes
static std::vector<uint16_t> ten_dids() {
    return {0xF190, 0xF187, 0xF189, 0xF18C, 0xF186, 0x0100, 0x0101, 0x0102, 0x0200, 0xF190};
}

static void test_long_request_with_flow_control_parameters() {
    EcuConfig c = quiet_ecu();
    c.isotp_block_size = 2;
    c.isotp_st_min = 3;
    Rig r(c);
    Response a = r.client->read_did(ten_dids());
    CHECK(a.status == Status::Positive);
    CHECK_EQ(a.data[0], 0x62);
    // 21 bytes = FF + 3 CFs; blocks of 2 mean two flow controls and 3 ms between CFs of a block
    CHECK(a.elapsed_ms >= 3);
    CHECK(r.ecu->isotp_stats()->rx_messages == 1);
}

static void test_lost_flow_control_from_ecu_aborts_the_request() {
    Rig r(quiet_ecu());
    FaultRule drop;
    drop.match = match_isotp(0x7E8, 3);    // the first flow control the ECU sends back
    r.ecu_faults->add_rule(drop);
    Response a = r.client->read_did(ten_dids());
    CHECK(a.status == Status::TransportError);        // N_Bs: 1000 ms without flow control
    CHECK(a.error.find("N_Bs") != std::string::npos);
    CHECK(a.elapsed_ms >= 1000);
    // the ECU's reception is also stuck until N_Cr runs out; after that everything works again
    r.world.run(1100);
    Response b = r.client->tester_present();
    CHECK(b.ok());
    CHECK(r.client->read_did(ten_dids()).ok());
}

static void test_lost_consecutive_frame_in_request() {
    Rig r(quiet_ecu());
    FaultRule drop;
    drop.match = match_isotp(0x7E0, 2);    // the first CF the tester sends
    r.tester_faults->add_rule(drop);
    Response a = r.client->read_did(ten_dids());
    CHECK(a.status == Status::Timeout);               // the tester finished sending; nobody answers
    CHECK(r.ecu->isotp_stats()->rx_aborts >= 1);      // wrong sequence number on the next CF
    CHECK(r.client->read_did(ten_dids()).ok());       // and the link recovered
}

static void test_lost_consecutive_frame_in_response() {
    Rig r(quiet_ecu());
    FaultRule drop;
    drop.match = match_isotp(0x7E8, 2);
    drop.skip = 3;                         // the 4th CF of the 600 byte answer
    r.ecu_faults->add_rule(drop);
    Response a = r.client->read_did({0x0300});
    CHECK(a.status == Status::Timeout);
    CHECK(r.client->isotp_stats()->rx_aborts >= 1);
    Response b = r.client->read_did({0x0300});         // the rule is used up: this one is clean
    CHECK(b.status == Status::Positive);
    CHECK_EQ(b.data.size(), 603);
}

static void test_lost_last_consecutive_frame_times_out_with_n_cr() {
    Rig r(quiet_ecu());
    FaultRule drop;
    drop.match = match_isotp(0x7E8, 2);
    drop.skip = 85;                        // 603 bytes = FF + 85 CFs: lose the last one (the 86th CF)
    r.ecu_faults->add_rule(drop);
    Response a = r.client->read_did({0x0300});
    CHECK(a.status == Status::Timeout);
    CHECK_EQ(r.ecu_faults->rule(0).applied, 1);
    r.world.run(1100);
    CHECK(r.client->read_did({0x0300}).ok());          // the next request starts with a clean link
    CHECK_EQ(r.client->isotp_stats()->rx_aborts, 1);   // N_Cr expired, nothing half-delivered
}

static void test_ecu_stuck_sending_recovers_after_n_bs() {
    Rig r(quiet_ecu());
    FaultRule drop;
    drop.match = match_isotp(0x7E0, 3);    // the tester's flow control for the ECU's long answer
    r.tester_faults->add_rule(drop);
    CHECK(r.client->read_did({0x0300}).status == Status::Timeout);
    // the ECU waits for the missing flow control for N_Bs; a request sent meanwhile is answered afterwards
    Response b = r.client->tester_present();
    CHECK(b.status == Status::Timeout);                 // p2_client (300 ms) is shorter than the ECU's N_Bs
    r.world.run(1200);
    CHECK(r.client->tester_present().ok());
}

static void test_stmin_violation_is_counted_and_tolerated() {
    EcuConfig c = quiet_ecu();
    c.isotp_st_min = 20;                   // the ECU asks for 20 ms between CFs
    Rig r(c);
    auto raw = r.world.bus.connect("rude-tester");
    // 21 byte ReadDataByIdentifier of ten DIDs, sent without waiting
    std::vector<uint8_t> msg{0x22};
    for (uint16_t d : ten_dids()) { msg.push_back(d >> 8); msg.push_back(d & 0xFF); }
    raw->send(CanFrame(0x7E0, {0x10, (uint8_t)msg.size(), msg[0], msg[1], msg[2], msg[3], msg[4], msg[5]}));
    r.world.run(2);                        // flow control comes back
    uint8_t sn = 1;
    for (size_t off = 6; off < msg.size(); off += 7, sn++) {
        CanFrame f; f.id = 0x7E0; f.dlc = 8; f.data.fill(0xCC); f.data[0] = 0x20 | sn;
        for (size_t i = 0; i < 7 && off + i < msg.size(); i++) f.data[1 + i] = msg[off + i];
        raw->send(f);
        r.world.run(1);                    // 1 ms apart: faster than 20 ms
    }
    r.world.run(5);
    CHECK_EQ(r.ecu->isotp_stats()->stmin_violations, 2);
    CHECK_EQ(r.ecu->isotp_stats()->rx_messages, 1);
    CanFrame f; bool first_frame_of_answer = false;
    while (r.sniffer->receive(f)) if (f.id == 0x7E8 && f.data[0] == 0x10) first_frame_of_answer = true;
    CHECK(first_frame_of_answer);                      // the ECU did act on the request
}

static void test_duplicated_request_gives_two_answers_and_the_client_survives() {
    Rig r(quiet_ecu());
    FaultRule dup;
    dup.match = match_isotp(0x7E0, 0);
    dup.action = FaultRule::Action::Duplicate;
    r.tester_faults->add_rule(dup);
    Response a = r.client->tester_present();
    CHECK(a.status == Status::Positive);
    // the second 3E answer is still on its way; a different request must not mistake it for its own
    Response b = r.client->read_did({0xF189});
    CHECK(b.status == Status::Positive);
    CHECK(b.data[0] == 0x62);
}

static void test_delayed_answer_causes_timeout_then_recovers() {
    Rig r(quiet_ecu());
    FaultRule slow;
    slow.match = match_id(0x7E8);
    slow.action = FaultRule::Action::Delay;
    slow.delay_ms = 400;
    r.ecu_faults->add_rule(slow);
    Response a = r.client->read_did({0xF189});
    CHECK(a.status == Status::Timeout);               // p2_client is 300 ms
    CHECK(a.elapsed_ms >= 300);
    r.world.run(300);                                 // the late answer shows up and is dropped
    r.ecu_faults->clear_rules();
    CHECK(r.client->tester_present().ok());
}

static void test_corrupted_did_byte_gives_a_negative_answer_not_garbage() {
    Rig r(quiet_ecu());
    FaultRule flip;
    flip.match = match_isotp(0x7E0, 0);
    flip.action = FaultRule::Action::Corrupt;
    flip.corrupt_index = 3;                           // low byte of the DID in a single frame
    flip.corrupt_mask = 0x0F;
    r.tester_faults->add_rule(flip);
    Response a = r.client->read_did({0xF190});        // becomes 0xF19F on the wire
    CHECK(a.status == Status::Negative);
    CHECK_EQ(a.nrc, uds::nrc::RequestOutOfRange);
}

static void test_lost_tester_present_ends_the_session() {
    EcuConfig c = quiet_ecu();
    Rig r(c);
    r.client->session(0x03);
    FaultRule all;
    all.match = [](const CanFrame&) { return true; };
    all.count = 1000000;
    r.tester_faults->add_rule(all);                   // the tester's cable is cut
    for (int i = 0; i < 8; i++) r.client->tester_present(true);
    r.world.run(5000);
    CHECK(r.ecu->session() == uds::Session::Default);
}

static void test_many_requests_in_a_row() {
    Rig r(quiet_ecu());
    int ok = 0;
    for (int i = 0; i < 300; i++) {
        Response x = (i % 3 == 0) ? r.client->read_did({0x0300}) : (i % 3 == 1) ? r.client->read_did(ten_dids()) : r.client->tester_present();
        if (x.status == Status::Positive) ok++;
    }
    CHECK_EQ(ok, 300);
}

int main() {
    RUN(test_long_request_with_flow_control_parameters);
    RUN(test_lost_flow_control_from_ecu_aborts_the_request);
    RUN(test_lost_consecutive_frame_in_request);
    RUN(test_lost_consecutive_frame_in_response);
    RUN(test_lost_last_consecutive_frame_times_out_with_n_cr);
    RUN(test_ecu_stuck_sending_recovers_after_n_bs);
    RUN(test_stmin_violation_is_counted_and_tolerated);
    RUN(test_duplicated_request_gives_two_answers_and_the_client_survives);
    RUN(test_delayed_answer_causes_timeout_then_recovers);
    RUN(test_corrupted_did_byte_gives_a_negative_answer_not_garbage);
    RUN(test_lost_tester_present_ends_the_session);
    RUN(test_many_requests_in_a_row);
    return TEST_REPORT();
}
