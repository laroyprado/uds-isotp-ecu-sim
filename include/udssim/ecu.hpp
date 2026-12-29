#pragma once
// A simulated ECU that speaks UDS over ISO-TP. It never blocks: call poll() often (every millisecond
// is fine) from one thread. Time comes from the Clock, so a test can run it on simulated time.
#include <array>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "isotp/isotp.h"
#include "udssim/can_bus.hpp"
#include "udssim/clock.hpp"
#include "udssim/signals.hpp"
#include "udssim/uds.hpp"

namespace udssim {

struct EcuConfig {
    uint32_t request_id = 0x7E0;     // physical addressing: tester -> this ECU
    uint32_t response_id = 0x7E8;    // this ECU -> tester
    uint32_t functional_id = 0x7DF;  // functional addressing: tester -> all ECUs, single frames only
    bool extended_ids = false;

    unsigned p2_ms = 50;             // time within which the first answer is promised
    unsigned p2star_ms = 5000;       // after a "response pending" the final answer is promised within this
    unsigned s3_ms = 5000;           // a non-default session ends if no request arrives for this long
    unsigned reset_delay_ms = 50;    // time between the ECUReset answer and the actual reset

    unsigned nvm_write_ms = 120;     // simulated flash write time of WriteDataByIdentifier
    unsigned nvm_clear_ms = 80;      // simulated time to clear the DTC memory
    // Anything slower than p2_ms is answered with NRC 0x78 first.

    unsigned security_max_attempts = 3;
    unsigned security_delay_ms = 10000;  // lock-out time after too many wrong keys
    uint32_t seed = 0x1234ABCD;          // starts the pseudo random seeds (fixed for reproducible tests)

    unsigned broadcast_period_ms = 100;  // 0 turns the periodic signal frames off
    bool padding = true;
    uint8_t isotp_block_size = 0;        // flow control this ECU asks for when the tester sends a long request
    uint8_t isotp_st_min = 0;
};

class Ecu {
public:
    Ecu(CanBus& bus, const Clock& clock, EcuConfig cfg = {});
    ~Ecu();
    Ecu(const Ecu&) = delete;
    Ecu& operator=(const Ecu&) = delete;

    // Replaces the signal definitions (default: the three of contract/signals.cfg).
    void set_signals(SignalTable table);
    // Pins a signal to a value; without an override the simulator generates a slow moving one.
    void override_signal(const std::string& name, double physical);
    void clear_override(const std::string& name);
    double signal_value(const std::string& name) const;

    // DTC memory
    void add_supported_dtc(uint32_t code);          // known to the ECU, status 0
    void set_dtc_status(uint32_t code, uint8_t status);
    const std::vector<Dtc>& dtcs() const { return dtcs_; }

    // Read/write data identifiers
    struct Did {
        std::vector<uint8_t> value;
        std::function<std::vector<uint8_t>()> dynamic;  // if set, read() calls it instead of using `value`
        bool writable = false;
        bool security_to_read = false;
        bool security_to_write = true;
    };
    void set_did(uint16_t id, Did did);
    const Did* did(uint16_t id) const;

    void poll();

    // Called with one text line for every request received and every response sent.
    void set_trace(std::function<void(const std::string&)> trace) { trace_ = std::move(trace); }

    // Inspection, mainly for tests
    uds::Session session() const { return session_; }
    bool unlocked() const { return unlocked_; }
    unsigned reset_count() const { return reset_count_; }
    bool response_pending() const { return pending_.active; }
    const isotp_stats_t* isotp_stats() const { return ::isotp_stats(&phys_); }

private:
    struct Outcome;
    using Finish = std::function<Outcome()>;
    struct Outcome {
        enum class Kind { Positive, Negative, Silent, Deferred } kind = Kind::Silent;
        std::vector<uint8_t> payload;   // Positive: the whole response
        uint8_t nrc = 0;                // Negative
        unsigned delay_ms = 0;          // Deferred: processing time
        Finish finish;                  // Deferred: runs when the time is up
    };
    static Outcome positive(std::vector<uint8_t> p);
    static Outcome negative(uint8_t nrc);
    static Outcome silent();

    // ISO-TP glue
    static int send_cb(void* ctx, uint32_t id, int ext, const uint8_t* d, uint8_t len);
    static void phys_message(void* ctx, const uint8_t* d, uint16_t len);
    static void func_message(void* ctx, const uint8_t* d, uint16_t len);
    void init_links();
    void send_response(std::vector<uint8_t> bytes);
    void pump_outbox();

    // UDS
    void handle_request(const uint8_t* d, size_t n, bool functional);
    Outcome dispatch(const uint8_t* d, size_t n);
    bool allowed_in_session(uint8_t sid) const;
    Outcome svc_session(const uint8_t* d, size_t n);
    Outcome svc_tester_present(const uint8_t* d, size_t n);
    Outcome svc_reset(const uint8_t* d, size_t n);
    Outcome svc_read_did(const uint8_t* d, size_t n);
    Outcome svc_write_did(const uint8_t* d, size_t n);
    Outcome svc_read_dtc(const uint8_t* d, size_t n);
    Outcome svc_clear_dtc(const uint8_t* d, size_t n);
    Outcome svc_security(const uint8_t* d, size_t n);

    void enter_session(uds::Session s);
    void do_reset();
    void periodic();
    void install_default_data();
    std::map<std::string, double> current_values() const;
    double generated_value(const std::string& name) const;

    CanBus& bus_;
    const Clock& clock_;
    EcuConfig cfg_;
    uint32_t started_;

    isotp_link_t phys_{}, func_{};
    std::array<uint8_t, ISOTP_MAX_MESSAGE> phys_rx_{}, func_rx_{};
    std::vector<uint8_t> tx_current_;
    std::deque<std::vector<uint8_t>> outbox_;

    uds::Session session_ = uds::Session::Default;
    uint32_t last_request_ = 0;
    bool unlocked_ = false;
    bool seed_valid_ = false;
    uint32_t seed_ = 0, rng_;
    unsigned bad_keys_ = 0;
    uint32_t locked_until_ = 0;
    bool lockout_ = false;

    bool reset_scheduled_ = false;
    uint32_t reset_at_ = 0;
    unsigned reset_count_ = 0;

    struct Pending {
        bool active = false;
        uint8_t sid = 0;
        uint32_t finish_at = 0, next_notice = 0;
        Finish finish;
    } pending_;

    SignalTable signals_;
    std::map<std::string, double> overrides_;
    uint32_t next_broadcast_;
    std::vector<Dtc> dtcs_;
    std::map<uint16_t, Did> dids_;
    std::function<void(const std::string&)> trace_;
};

}  // namespace udssim
