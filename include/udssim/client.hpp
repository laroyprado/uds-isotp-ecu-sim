#pragma once
// A UDS diagnostic client (the "tester"). request() blocks until the answer, a timeout or a transport
// error; while it waits it calls `idle`, which by default sleeps on the bus. On simulated time the
// test passes a function that advances the clock and polls the ECU instead.
#include <functional>
#include <string>
#include <vector>

#include "isotp/isotp.h"
#include "udssim/can_bus.hpp"
#include "udssim/clock.hpp"
#include "udssim/uds.hpp"

namespace udssim {

struct ClientConfig {
    uint32_t request_id = 0x7E0;
    uint32_t response_id = 0x7E8;
    uint32_t functional_id = 0x7DF;
    bool extended_ids = false;
    unsigned p2_client_ms = 300;       // wait for the first answer (the ECU promises 50 ms; this leaves room)
    unsigned p2star_client_ms = 6000;  // wait after each "response pending"
    unsigned max_pending = 20;         // give up after this many NRC 0x78
    bool padding = true;
    uint8_t block_size = 0;            // flow control we ask for when the ECU sends a long answer
    uint8_t st_min = 0;
};

struct Response {
    enum class Status {
        Positive,        // `data` holds the whole positive response
        Negative,        // `nrc` holds the code
        Timeout,         // no (final) answer in time
        TransportError,  // ISO-TP could not send the request; `error` says why
        NoReply          // the request asked for no positive response and none came
    };
    Status status = Status::Timeout;
    std::vector<uint8_t> data;
    uint8_t nrc = 0;
    unsigned pending_count = 0;        // how many "response pending" came before the final answer
    uint32_t elapsed_ms = 0;
    std::string error;

    bool ok() const { return status == Status::Positive || status == Status::NoReply; }
    std::string describe() const;      // one line for logs and the command line
};

class Client {
public:
    Client(CanBus& bus, const Clock& clock, ClientConfig cfg = {}, std::function<void()> idle = {});
    Client(const Client&) = delete;
    Client& operator=(const Client&) = delete;

    Response request(const std::vector<uint8_t>& req, bool expect_reply = true);
    // Functional addressing (to everyone): one single frame, so at most 7 bytes. Answers come from any ECU.
    Response request_functional(const std::vector<uint8_t>& req, bool expect_reply = true);

    Response session(uint8_t session, bool suppress_positive = false);
    Response tester_present(bool suppress_positive = false);
    Response read_did(const std::vector<uint16_t>& dids);
    Response write_did(uint16_t did, const std::vector<uint8_t>& data);
    Response read_dtc_count(uint8_t status_mask);
    Response read_dtc_by_status(uint8_t status_mask);
    Response read_supported_dtcs();
    Response clear_dtc(uint32_t group = 0xFFFFFF);
    Response ecu_reset(uint8_t type = 0x01);
    // Seed request, key computed with the demo algorithm, key send. Returns the answer to the key.
    Response unlock(uint8_t level = 0x01);

    // The (DTC, status) records of a positive 0x19 answer for sub-functions 0x02 and 0x0A.
    static std::vector<Dtc> parse_dtc_records(const Response& r);

    const isotp_stats_t* isotp_stats() const { return ::isotp_stats(&link_); }

private:
    static int send_cb(void* ctx, uint32_t id, int ext, const uint8_t* d, uint8_t len);
    static void message_cb(void* ctx, const uint8_t* d, uint16_t len);
    static void event_cb(void* ctx, isotp_event_t ev, isotp_result_t r);
    void pump();

    CanBus& bus_;
    const Clock& clock_;
    ClientConfig cfg_;
    std::function<void()> idle_;
    isotp_link_t link_{};
    std::vector<uint8_t> rx_buf_, tx_buf_;
    std::vector<uint8_t> inbox_;
    bool have_message_ = false;
    bool tx_done_ = false, tx_failed_ = false;
    isotp_result_t tx_error_ = ISOTP_OK;
};

}  // namespace udssim
