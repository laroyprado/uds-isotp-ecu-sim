#include "udssim/logging_bus.hpp"

#include <cstdio>

namespace udssim {

LoggingBus::LoggingBus(std::unique_ptr<CanBus> inner, std::ostream& out, const Clock& clock, std::string iface,
                       double epoch)
    : inner_(std::move(inner)), out_(out), clock_(clock), iface_(std::move(iface)), epoch_(epoch),
      start_(clock.now_ms()) {}

void LoggingBus::log(const CanFrame& f) {
    double t = epoch_ + static_cast<double>(static_cast<uint32_t>(clock_.now_ms() - start_)) / 1000.0;
    char ts[48];
    std::snprintf(ts, sizeof ts, "(%.6f)", t);
    out_ << ts << ' ' << iface_ << ' ' << to_candump_text(f) << '\n';
}

SendResult LoggingBus::send(const CanFrame& frame) {
    SendResult r = inner_->send(frame);
    if (r == SendResult::Ok) log(frame);
    return r;
}

bool LoggingBus::receive(CanFrame& frame) {
    if (!inner_->receive(frame)) return false;
    log(frame);
    return true;
}

}  // namespace udssim
