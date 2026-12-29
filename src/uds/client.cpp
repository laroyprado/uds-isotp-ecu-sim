#include "udssim/client.hpp"

#include <algorithm>
#include <cstdio>

namespace udssim {

using namespace uds;

std::string Response::describe() const {
    char buf[160];
    switch (status) {
    case Status::Positive:
        return "positive: " + to_hex(data);
    case Status::Negative:
        std::snprintf(buf, sizeof buf, "negative: NRC 0x%02X %s", nrc, nrc_name(nrc));
        return buf;
    case Status::Timeout:
        return "timeout" + (error.empty() ? std::string() : ": " + error);
    case Status::TransportError:
        return "transport error: " + error;
    case Status::NoReply:
        return "no reply (as requested)";
    }
    return "?";
}

Client::Client(CanBus& bus, const Clock& clock, ClientConfig cfg, std::function<void()> idle)
    : bus_(bus), clock_(clock), cfg_(cfg), idle_(std::move(idle)), rx_buf_(ISOTP_MAX_MESSAGE) {
    if (!idle_) idle_ = [this] { bus_.wait(1); };
    isotp_config_t c;
    isotp_config_init(&c);
    c.tx_id = cfg_.request_id;
    c.rx_id = cfg_.response_id;
    c.extended = cfg_.extended_ids;
    c.rx_buf = rx_buf_.data();
    c.rx_cap = static_cast<uint16_t>(rx_buf_.size());
    c.padding = cfg_.padding;
    c.block_size = cfg_.block_size;
    c.st_min = cfg_.st_min;
    c.send = &Client::send_cb;
    c.send_ctx = this;
    c.on_message = &Client::message_cb;
    c.on_event = &Client::event_cb;
    c.cb_ctx = this;
    isotp_init(&link_, &c);
}

int Client::send_cb(void* ctx, uint32_t id, int ext, const uint8_t* d, uint8_t len) {
    Client* c = static_cast<Client*>(ctx);
    switch (c->bus_.send(CanFrame(id, d, len, ext != 0))) {
    case SendResult::Ok: return ISOTP_SEND_OK;
    case SendResult::Busy: return ISOTP_SEND_BUSY;
    default: return ISOTP_SEND_ERR;
    }
}

void Client::message_cb(void* ctx, const uint8_t* d, uint16_t len) {
    Client* c = static_cast<Client*>(ctx);
    c->inbox_.assign(d, d + len);
    c->have_message_ = true;
}

void Client::event_cb(void* ctx, isotp_event_t ev, isotp_result_t r) {
    Client* c = static_cast<Client*>(ctx);
    if (ev == ISOTP_EV_TX_DONE) c->tx_done_ = true;
    else if (ev == ISOTP_EV_TX_ABORTED) { c->tx_failed_ = true; c->tx_error_ = r; }
}

void Client::pump() {
    CanFrame f;
    while (bus_.receive(f)) isotp_on_frame(&link_, clock_.now_ms(), f.id, f.extended, f.data.data(), f.dlc);
    isotp_poll(&link_, clock_.now_ms());
}

Response Client::request(const std::vector<uint8_t>& req, bool expect_reply) {
    Response r;
    uint32_t start = clock_.now_ms();
    auto finish = [&](Response::Status s) {
        r.status = s;
        r.elapsed_ms = clock_.now_ms() - start;
        return r;
    };
    if (req.empty()) { r.error = "empty request"; return finish(Response::Status::TransportError); }

    pump();                                   // old answers that arrived late are not ours
    have_message_ = false;
    tx_done_ = tx_failed_ = false;
    tx_buf_ = req;
    isotp_result_t rc = isotp_send(&link_, clock_.now_ms(), tx_buf_.data(), static_cast<uint16_t>(tx_buf_.size()));
    if (rc != ISOTP_OK) { r.error = isotp_strerror(rc); return finish(Response::Status::TransportError); }

    bool armed = false;
    uint32_t deadline = 0;
    for (;;) {
        pump();
        uint32_t now = clock_.now_ms();
        if (tx_failed_) { r.error = isotp_strerror(tx_error_); return finish(Response::Status::TransportError); }
        if (tx_done_ && !armed) { armed = true; deadline = now + cfg_.p2_client_ms; }

        if (have_message_) {
            have_message_ = false;
            const std::vector<uint8_t>& m = inbox_;
            if (m.size() == 3 && m[0] == sid::NegativeResponse && m[1] == req[0]) {
                if (m[2] == nrc::ResponsePending) {
                    if (++r.pending_count > cfg_.max_pending) { r.error = "too many 'response pending'"; return finish(Response::Status::Timeout); }
                    deadline = now + cfg_.p2star_client_ms;
                    continue;
                }
                r.nrc = m[2];
                r.data = m;
                return finish(Response::Status::Negative);
            }
            if (!m.empty() && m[0] == sid::positive(req[0])) {
                r.data = m;
                return finish(Response::Status::Positive);
            }
            // anything else is an answer to something we did not ask: ignore it
        }
        if (armed && static_cast<int32_t>(now - deadline) >= 0) {
            return finish(expect_reply ? Response::Status::Timeout : Response::Status::NoReply);
        }
        idle_();
    }
}

Response Client::request_functional(const std::vector<uint8_t>& req, bool expect_reply) {
    if (req.empty() || req.size() > 7) {
        Response r;
        r.status = Response::Status::TransportError;
        r.error = "functional requests must be 1 to 7 bytes (single frame)";
        return r;
    }
    // Build the single frame by hand on the functional id; the answer comes through the normal link.
    std::vector<uint8_t> sf(8, 0xCC);
    sf[0] = static_cast<uint8_t>(req.size());
    std::copy(req.begin(), req.end(), sf.begin() + 1);
    Response r;
    uint32_t start = clock_.now_ms();
    pump();
    have_message_ = false;
    if (bus_.send(CanFrame(cfg_.functional_id, sf.data(), cfg_.padding ? 8 : static_cast<uint8_t>(req.size() + 1), cfg_.extended_ids)) != SendResult::Ok) {
        r.status = Response::Status::TransportError;
        r.error = "bus refused the frame";
        return r;
    }
    uint32_t deadline = clock_.now_ms() + cfg_.p2_client_ms;
    for (;;) {
        pump();
        uint32_t now = clock_.now_ms();
        if (have_message_) {
            have_message_ = false;
            if (inbox_.size() >= 1 && inbox_[0] == sid::positive(req[0])) {
                r.data = inbox_;
                r.status = Response::Status::Positive;
                r.elapsed_ms = now - start;
                return r;
            }
            if (inbox_.size() == 3 && inbox_[0] == sid::NegativeResponse && inbox_[1] == req[0]) {
                r.data = inbox_;
                r.nrc = inbox_[2];
                r.status = Response::Status::Negative;
                r.elapsed_ms = now - start;
                return r;
            }
        }
        if (static_cast<int32_t>(now - deadline) >= 0) {
            r.status = expect_reply ? Response::Status::Timeout : Response::Status::NoReply;
            r.elapsed_ms = now - start;
            return r;
        }
        idle_();
    }
}

Response Client::session(uint8_t s, bool suppress) {
    return request({sid::DiagnosticSessionControl, static_cast<uint8_t>(s | (suppress ? 0x80 : 0))}, !suppress);
}
Response Client::tester_present(bool suppress) {
    return request({sid::TesterPresent, static_cast<uint8_t>(suppress ? 0x80 : 0x00)}, !suppress);
}
Response Client::read_did(const std::vector<uint16_t>& dids) {
    std::vector<uint8_t> req{sid::ReadDataByIdentifier};
    for (uint16_t d : dids) { req.push_back(static_cast<uint8_t>(d >> 8)); req.push_back(static_cast<uint8_t>(d)); }
    return request(req);
}
Response Client::write_did(uint16_t did, const std::vector<uint8_t>& data) {
    std::vector<uint8_t> req{sid::WriteDataByIdentifier, static_cast<uint8_t>(did >> 8), static_cast<uint8_t>(did)};
    req.insert(req.end(), data.begin(), data.end());
    return request(req);
}
Response Client::read_dtc_count(uint8_t mask) { return request({sid::ReadDtcInformation, 0x01, mask}); }
Response Client::read_dtc_by_status(uint8_t mask) { return request({sid::ReadDtcInformation, 0x02, mask}); }
Response Client::read_supported_dtcs() { return request({sid::ReadDtcInformation, 0x0A}); }
Response Client::clear_dtc(uint32_t g) {
    return request({sid::ClearDiagnosticInformation, static_cast<uint8_t>(g >> 16), static_cast<uint8_t>(g >> 8), static_cast<uint8_t>(g)});
}
Response Client::ecu_reset(uint8_t type) { return request({sid::EcuReset, type}); }

Response Client::unlock(uint8_t level) {
    uint8_t seed_sub = static_cast<uint8_t>(level * 2 - 1), key_sub = static_cast<uint8_t>(level * 2);
    Response s = request({sid::SecurityAccess, seed_sub});
    if (!s.ok() || s.data.size() != 6) return s;
    uint32_t seed = static_cast<uint32_t>(s.data[2]) << 24 | static_cast<uint32_t>(s.data[3]) << 16 | static_cast<uint32_t>(s.data[4]) << 8 | s.data[5];
    if (seed == 0) return s;   // the ECU says it is already unlocked
    uint32_t key = compute_key(seed);
    return request({sid::SecurityAccess, key_sub, static_cast<uint8_t>(key >> 24), static_cast<uint8_t>(key >> 16),
                    static_cast<uint8_t>(key >> 8), static_cast<uint8_t>(key)});
}

std::vector<Dtc> Client::parse_dtc_records(const Response& r) {
    std::vector<Dtc> out;
    if (r.status != Response::Status::Positive || r.data.size() < 3) return out;
    for (size_t i = 3; i + 4 <= r.data.size(); i += 4) {
        out.push_back({static_cast<uint32_t>(r.data[i]) << 16 | static_cast<uint32_t>(r.data[i + 1]) << 8 | r.data[i + 2], r.data[i + 3]});
    }
    return out;
}

}  // namespace udssim
