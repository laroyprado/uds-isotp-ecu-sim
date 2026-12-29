#include "udssim/ecu.hpp"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <sstream>

namespace udssim {

using namespace uds;

static bool reached(uint32_t now, uint32_t t) { return static_cast<int32_t>(now - t) >= 0; }

Ecu::Outcome Ecu::positive(std::vector<uint8_t> p) {
    Outcome o;
    o.kind = Outcome::Kind::Positive;
    o.payload = std::move(p);
    return o;
}
Ecu::Outcome Ecu::negative(uint8_t code) {
    Outcome o;
    o.kind = Outcome::Kind::Negative;
    o.nrc = code;
    return o;
}
Ecu::Outcome Ecu::silent() { return Outcome{}; }


Ecu::Ecu(CanBus& bus, const Clock& clock, EcuConfig cfg)
    : bus_(bus), clock_(clock), cfg_(cfg), started_(clock.now_ms()), last_request_(clock.now_ms()),
      rng_(cfg.seed ? cfg.seed : 1u), next_broadcast_(clock.now_ms() + cfg.broadcast_period_ms) {
    std::istringstream in(default_signals_text());
    std::vector<std::string> errors;
    SignalTable t;
    t.load(in, errors);
    install_default_data();
    set_signals(std::move(t));
    init_links();
}

Ecu::~Ecu() = default;

void Ecu::init_links() {
    isotp_config_t c;
    isotp_config_init(&c);
    c.tx_id = cfg_.response_id;
    c.rx_id = cfg_.request_id;
    c.extended = cfg_.extended_ids;
    c.rx_buf = phys_rx_.data();
    c.rx_cap = static_cast<uint16_t>(phys_rx_.size());
    c.padding = cfg_.padding;
    c.block_size = cfg_.isotp_block_size;
    c.st_min = cfg_.isotp_st_min;
    c.send = &Ecu::send_cb;
    c.send_ctx = this;
    c.on_message = &Ecu::phys_message;
    c.cb_ctx = this;
    isotp_init(&phys_, &c);

    c.rx_id = cfg_.functional_id;
    c.rx_buf = func_rx_.data();
    c.rx_cap = 8;
    c.single_frame_only = 1;
    c.on_message = &Ecu::func_message;
    isotp_init(&func_, &c);
}

void Ecu::install_default_data() {
    auto text = [](const char* s) { return std::vector<uint8_t>(s, s + std::strlen(s)); };
    set_did(0xF190, {text("UDSSIM00000000001")});
    set_did(0xF187, {text("SIM-ECU-0001")});
    set_did(0xF189, {text("0.1.0")});
    set_did(0xF18C, {text("SN0000000001")});
    Did active;
    active.value = {1};
    active.dynamic = [this] { return std::vector<uint8_t>{static_cast<uint8_t>(session_)}; };
    set_did(0xF186, active);
    Did config;                      // a writable parameter: extended session and security access needed
    config.value = {0, 0, 0, 0};
    config.writable = true;
    set_did(0x0200, config);
    Did blob;                        // 600 bytes: always a multi-frame answer
    blob.value.resize(600);
    for (size_t i = 0; i < blob.value.size(); ++i) blob.value[i] = static_cast<uint8_t>(i * 7 + 3);
    set_did(0x0300, blob);
    Did guarded;                     // can only be read after security access
    guarded.value = {0xC0, 0xFF, 0xEE, 0x01};
    guarded.security_to_read = true;
    set_did(0x0301, guarded);
    for (uint32_t code : {0x021700u, 0x030000u, 0xC10000u}) add_supported_dtc(code);
}

void Ecu::set_signals(SignalTable table) {
    signals_ = std::move(table);
    for (auto it = dids_.begin(); it != dids_.end();) it = (it->first >= 0x0100 && it->first <= 0x01FF) ? dids_.erase(it) : std::next(it);
    uint16_t did = 0x0100;
    for (const Signal& s : signals_.all()) {
        Did d;
        std::string name = s.name;
        d.value.assign((s.length + 7) / 8, 0);
        d.dynamic = [this, name] {
            const Signal* sig = signals_.find(name);
            return sig ? signals_.raw_bytes(*sig, signal_value(name)) : std::vector<uint8_t>{};
        };
        set_did(did++, std::move(d));
    }
}

void Ecu::override_signal(const std::string& name, double v) { overrides_[name] = v; }
void Ecu::clear_override(const std::string& name) { overrides_.erase(name); }

double Ecu::generated_value(const std::string& name) const {
    uint32_t t = clock_.now_ms() - started_;
    double rpm = 800.0 + 0.22 * (t % 20000 < 10000 ? t % 20000 : 20000 - t % 20000);
    if (name == "engine_rpm") return rpm;
    if (name == "coolant_temp") return 20.0 + std::min(75.0, t / 1000.0 * 1.5);
    if (name == "vehicle_speed") return std::max(0.0, (rpm - 800.0) / 25.0);
    return 0.0;
}

double Ecu::signal_value(const std::string& name) const {
    auto it = overrides_.find(name);
    return it != overrides_.end() ? it->second : generated_value(name);
}

std::map<std::string, double> Ecu::current_values() const {
    std::map<std::string, double> v;
    for (const Signal& s : signals_.all()) v[s.name] = signal_value(s.name);
    return v;
}

void Ecu::add_supported_dtc(uint32_t code) {
    for (const Dtc& d : dtcs_) if (d.code == code) return;
    dtcs_.push_back({code, 0});
}

void Ecu::set_dtc_status(uint32_t code, uint8_t status) {
    add_supported_dtc(code);
    for (Dtc& d : dtcs_) if (d.code == code) d.status = status;
}

void Ecu::set_did(uint16_t id, Did did) { dids_[id] = std::move(did); }
const Ecu::Did* Ecu::did(uint16_t id) const {
    auto it = dids_.find(id);
    return it == dids_.end() ? nullptr : &it->second;
}


int Ecu::send_cb(void* ctx, uint32_t id, int ext, const uint8_t* d, uint8_t len) {
    Ecu* e = static_cast<Ecu*>(ctx);
    switch (e->bus_.send(CanFrame(id, d, len, ext != 0))) {
    case SendResult::Ok: return ISOTP_SEND_OK;
    case SendResult::Busy: return ISOTP_SEND_BUSY;
    default: return ISOTP_SEND_ERR;
    }
}
void Ecu::phys_message(void* ctx, const uint8_t* d, uint16_t len) { static_cast<Ecu*>(ctx)->handle_request(d, len, false); }
void Ecu::func_message(void* ctx, const uint8_t* d, uint16_t len) { static_cast<Ecu*>(ctx)->handle_request(d, len, true); }

void Ecu::send_response(std::vector<uint8_t> bytes) {
    if (trace_) {
        std::string t = "response " + to_hex(bytes.data(), std::min<size_t>(bytes.size(), 16));
        if (bytes.size() > 16) t += " ... (" + std::to_string(bytes.size()) + " bytes)";
        if (bytes.size() == 3 && bytes[0] == sid::NegativeResponse) t += std::string("   ") + nrc_name(bytes[2]);
        trace_(t);
    }
    outbox_.push_back(std::move(bytes));
    pump_outbox();
}

void Ecu::pump_outbox() {
    while (!outbox_.empty() && !isotp_tx_busy(&phys_)) {
        tx_current_ = std::move(outbox_.front());
        outbox_.pop_front();
        if (isotp_send(&phys_, clock_.now_ms(), tx_current_.data(), static_cast<uint16_t>(tx_current_.size())) != ISOTP_OK) break;
    }
}


void Ecu::poll() {
    uint32_t now = clock_.now_ms();
    CanFrame f;
    while (bus_.receive(f)) {
        isotp_on_frame(&func_, now, f.id, f.extended, f.data.data(), f.dlc);
        isotp_on_frame(&phys_, now, f.id, f.extended, f.data.data(), f.dlc);
    }
    isotp_poll(&func_, now);
    isotp_poll(&phys_, now);

    if (reset_scheduled_ && reached(now, reset_at_)) do_reset();
    if (session_ != Session::Default && reached(now, last_request_ + cfg_.s3_ms)) enter_session(Session::Default);  // S3 timeout
    if (lockout_ && reached(now, locked_until_)) { lockout_ = false; bad_keys_ = 0; }

    if (pending_.active) {
        if (reached(now, pending_.finish_at)) {
            Finish fin = std::move(pending_.finish);
            uint8_t sid = pending_.sid;
            pending_ = Pending{};
            Outcome o = fin();
            if (o.kind == Outcome::Kind::Positive) send_response(std::move(o.payload));
            else if (o.kind == Outcome::Kind::Negative) send_response({sid::NegativeResponse, sid, o.nrc});
        } else if (reached(now, pending_.next_notice)) {
            send_response({sid::NegativeResponse, pending_.sid, nrc::ResponsePending});
            pending_.next_notice = now + cfg_.p2star_ms * 8 / 10;
        }
    }
    pump_outbox();
    periodic();
}

void Ecu::periodic() {
    if (!cfg_.broadcast_period_ms) return;
    uint32_t now = clock_.now_ms();
    if (!reached(now, next_broadcast_)) return;
    next_broadcast_ = now + cfg_.broadcast_period_ms;
    for (const CanFrame& f : signals_.encode(current_values())) bus_.send(f);
}

void Ecu::enter_session(Session s) {
    if (s != session_) {
        unlocked_ = false;          // a new session starts locked
        seed_valid_ = false;
    }
    session_ = s;
}

void Ecu::do_reset() {
    reset_scheduled_ = false;
    ++reset_count_;
    enter_session(Session::Default);
    unlocked_ = false;
    seed_valid_ = false;
    pending_ = Pending{};
    outbox_.clear();
    isotp_reset(&phys_);
    last_request_ = clock_.now_ms();
}


void Ecu::handle_request(const uint8_t* d, size_t n, bool functional) {
    if (n == 0) return;
    uint32_t now = clock_.now_ms();
    uint8_t s = d[0];
    if (trace_) {
        std::string t = std::string("request  ") + (functional ? "[functional] " : "") + to_hex(d, std::min<size_t>(n, 16));
        if (n > 16) t += " ... (" + std::to_string(n) + " bytes)";
        trace_(t + "   " + service_name(s));
    }
    if (pending_.active) {
        bool quiet = s == sid::TesterPresent && n >= 2 && (d[1] & 0x80);
        if (!functional && !quiet) send_response({sid::NegativeResponse, s, nrc::BusyRepeatRequest});
        return;
    }
    last_request_ = now;    // S3 restarts with every request

    Outcome o = dispatch(d, n);
    switch (o.kind) {
    case Outcome::Kind::Silent: break;
    case Outcome::Kind::Positive: send_response(std::move(o.payload)); break;
    case Outcome::Kind::Negative: {
        // functional requests do not get answers for "not supported here" (ISO 14229-1, 7.5.2)
        bool quiet = functional && (o.nrc == nrc::ServiceNotSupported || o.nrc == nrc::SubFunctionNotSupported ||
                                    o.nrc == nrc::RequestOutOfRange || o.nrc == nrc::SubFunctionNotSupportedInActiveSession ||
                                    o.nrc == nrc::ServiceNotSupportedInActiveSession);
        if (!quiet) send_response({sid::NegativeResponse, s, o.nrc});
        break;
    }
    case Outcome::Kind::Deferred:
        send_response({sid::NegativeResponse, s, nrc::ResponsePending});
        pending_.active = true;
        pending_.sid = s;
        pending_.finish_at = now + o.delay_ms;
        pending_.next_notice = now + cfg_.p2star_ms * 8 / 10;
        pending_.finish = std::move(o.finish);
        break;
    }
}

bool Ecu::allowed_in_session(uint8_t s) const {
    if (s == sid::SecurityAccess || s == sid::WriteDataByIdentifier) return session_ != Session::Default;
    return true;
}

Ecu::Outcome Ecu::dispatch(const uint8_t* d, size_t n) {
    uint8_t s = d[0];
    switch (s) {
    case sid::DiagnosticSessionControl:
    case sid::EcuReset:
    case sid::ClearDiagnosticInformation:
    case sid::ReadDtcInformation:
    case sid::ReadDataByIdentifier:
    case sid::SecurityAccess:
    case sid::WriteDataByIdentifier:
    case sid::TesterPresent:
        break;
    default:
        return negative(nrc::ServiceNotSupported);
    }
    if (!allowed_in_session(s)) return negative(nrc::ServiceNotSupportedInActiveSession);
    switch (s) {
    case sid::DiagnosticSessionControl: return svc_session(d, n);
    case sid::EcuReset: return svc_reset(d, n);
    case sid::ClearDiagnosticInformation: return svc_clear_dtc(d, n);
    case sid::ReadDtcInformation: return svc_read_dtc(d, n);
    case sid::ReadDataByIdentifier: return svc_read_did(d, n);
    case sid::SecurityAccess: return svc_security(d, n);
    case sid::WriteDataByIdentifier: return svc_write_did(d, n);
    default: return svc_tester_present(d, n);
    }
}

Ecu::Outcome Ecu::svc_session(const uint8_t* d, size_t n) {
    if (n != 2) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
    uint8_t sub = d[1] & 0x7F;
    if (sub < 1 || sub > 3) return negative(nrc::SubFunctionNotSupported);
    enter_session(static_cast<Session>(sub));
    if (d[1] & 0x80) return silent();
    uint16_t p2s = static_cast<uint16_t>(cfg_.p2star_ms / 10);   // P2* is reported in units of 10 ms
    return positive({sid::positive(sid::DiagnosticSessionControl), sub, static_cast<uint8_t>(cfg_.p2_ms >> 8),
                     static_cast<uint8_t>(cfg_.p2_ms), static_cast<uint8_t>(p2s >> 8), static_cast<uint8_t>(p2s)});
}

Ecu::Outcome Ecu::svc_tester_present(const uint8_t*d, size_t n) {
    if (n != 2) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
    if ((d[1] & 0x7F) != 0) return negative(nrc::SubFunctionNotSupported);
    if (d[1] & 0x80) return silent();
    return positive({sid::positive(sid::TesterPresent), 0x00});
}

Ecu::Outcome Ecu::svc_reset(const uint8_t* d, size_t n) {
    if (n != 2) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
    uint8_t sub = d[1] & 0x7F;
    if (sub < 1 || sub > 3) return negative(nrc::SubFunctionNotSupported);
    reset_scheduled_ = true;
    reset_at_ = clock_.now_ms() + cfg_.reset_delay_ms;
    if (d[1] & 0x80) return silent();
    return positive({sid::positive(sid::EcuReset), sub});
}

Ecu::Outcome Ecu::svc_read_did(const uint8_t* d, size_t n) {
    if (n < 3 || (n - 1) % 2 != 0) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
    std::vector<uint8_t> out{sid::positive(sid::ReadDataByIdentifier)};
    for (size_t i = 1; i < n; i += 2) {
        uint16_t id = static_cast<uint16_t>(d[i] << 8 | d[i + 1]);
        const Did* e = did(id);
        if (!e) return negative(nrc::RequestOutOfRange);
        if (e->security_to_read && !unlocked_) return negative(nrc::SecurityAccessDenied);
        out.push_back(d[i]);
        out.push_back(d[i + 1]);
        std::vector<uint8_t> v = e->dynamic ? e->dynamic() : e->value;
        out.insert(out.end(), v.begin(), v.end());
        if (out.size() > ISOTP_MAX_MESSAGE) return negative(nrc::ResponseTooLong);
    }
    return positive(std::move(out));
}

Ecu::Outcome Ecu::svc_write_did(const uint8_t* d, size_t n) {
    if (n < 4) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
    uint16_t id = static_cast<uint16_t>(d[1] << 8 | d[2]);
    auto it = dids_.find(id);
    if (it == dids_.end() || !it->second.writable) return negative(nrc::RequestOutOfRange);
    if (n - 3 != it->second.value.size()) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
    if (it->second.security_to_write && !unlocked_) return negative(nrc::SecurityAccessDenied);
    std::vector<uint8_t> data(d + 3, d + n);
    std::vector<uint8_t> ack{sid::positive(sid::WriteDataByIdentifier), d[1], d[2]};
    auto commit = [this, id, data, ack]() {
        dids_[id].value = data;
        return positive(ack);
    };
    if (cfg_.nvm_write_ms <= cfg_.p2_ms) return commit();
    Outcome o;
    o.kind = Outcome::Kind::Deferred;
    o.delay_ms = cfg_.nvm_write_ms;
    o.finish = commit;
    return o;
}

Ecu::Outcome Ecu::svc_read_dtc(const uint8_t* d, size_t n) {
    if (n < 2) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
    const uint8_t avail = 0xFF;
    uint8_t sub = d[1];
    std::vector<uint8_t> out{sid::positive(sid::ReadDtcInformation), sub, avail};
    auto record = [&](const Dtc& t) {
        out.push_back(static_cast<uint8_t>(t.code >> 16));
        out.push_back(static_cast<uint8_t>(t.code >> 8));
        out.push_back(static_cast<uint8_t>(t.code));
        out.push_back(t.status);
    };
    switch (sub) {
    case 0x01: {
        if (n != 3) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
        uint16_t count = 0;
        for (const Dtc& t : dtcs_) if (t.status & d[2] & avail) ++count;
        out.push_back(0x01);   // DTC format identifier: ISO 14229-1 (3 byte DTC)
        out.push_back(static_cast<uint8_t>(count >> 8));
        out.push_back(static_cast<uint8_t>(count));
        return positive(std::move(out));
    }
    case 0x02:
        if (n != 3) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
        for (const Dtc& t : dtcs_) if (t.status & d[2] & avail) record(t);
        return positive(std::move(out));
    case 0x0A:
        if (n != 2) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
        for (const Dtc& t : dtcs_) record(t);
        return positive(std::move(out));
    default:
        return negative(nrc::SubFunctionNotSupported);
    }
}

Ecu::Outcome Ecu::svc_clear_dtc(const uint8_t* d, size_t n) {
    if (n != 4) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
    uint32_t group = static_cast<uint32_t>(d[1]) << 16 | static_cast<uint32_t>(d[2]) << 8 | d[3];
    bool known = group == 0xFFFFFF;
    for (const Dtc& t : dtcs_) if (t.code == group) known = true;
    if (!known) return negative(nrc::RequestOutOfRange);
    auto clear = [this, group]() {
        for (Dtc& t : dtcs_) if (group == 0xFFFFFF || t.code == group) t.status = 0;
        return positive({sid::positive(sid::ClearDiagnosticInformation)});
    };
    if (cfg_.nvm_clear_ms <= cfg_.p2_ms) return clear();
    Outcome o;
    o.kind = Outcome::Kind::Deferred;
    o.delay_ms = cfg_.nvm_clear_ms;
    o.finish = clear;
    return o;
}

Ecu::Outcome Ecu::svc_security(const uint8_t* d, size_t n) {
    if (n < 2) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
    uint8_t sub = d[1];
    uint32_t now = clock_.now_ms();
    if (sub == 0x01) {
        if (n != 2) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
        if (lockout_ && !reached(now, locked_until_)) return negative(nrc::RequiredTimeDelayNotExpired);
        if (unlocked_) return positive({sid::positive(sid::SecurityAccess), 0x01, 0, 0, 0, 0});   // zero seed: already unlocked
        rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5;      // xorshift32
        seed_ = rng_;
        seed_valid_ = true;
        return positive({sid::positive(sid::SecurityAccess), 0x01, static_cast<uint8_t>(seed_ >> 24),
                         static_cast<uint8_t>(seed_ >> 16), static_cast<uint8_t>(seed_ >> 8), static_cast<uint8_t>(seed_)});
    }
    if (sub == 0x02) {
        if (n != 6) return negative(nrc::IncorrectMessageLengthOrInvalidFormat);
        if (lockout_ && !reached(now, locked_until_)) return negative(nrc::RequiredTimeDelayNotExpired);
        if (!seed_valid_) return negative(nrc::RequestSequenceError);
        seed_valid_ = false;
        uint32_t key = static_cast<uint32_t>(d[2]) << 24 | static_cast<uint32_t>(d[3]) << 16 | static_cast<uint32_t>(d[4]) << 8 | d[5];
        if (key == compute_key(seed_)) {
            unlocked_ = true;
            bad_keys_ = 0;
            return positive({sid::positive(sid::SecurityAccess), 0x02});
        }
        if (++bad_keys_ >= cfg_.security_max_attempts) {
            lockout_ = true;
            locked_until_ = now + cfg_.security_delay_ms;
            return negative(nrc::ExceededNumberOfAttempts);
        }
        return negative(nrc::InvalidKey);
    }
    return negative(nrc::SubFunctionNotSupported);
}

}  // namespace udssim
