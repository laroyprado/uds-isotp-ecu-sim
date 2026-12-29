#pragma once
// A CanBus decorator that writes every frame this node sends or receives to a stream in the
// `candump -L` text format, e.g. "(1700000000.012000) vcan0 7E0#0322F190". cpp-can-gateway can
// replay such a file.
#include <memory>
#include <mutex>
#include <ostream>
#include <string>

#include "udssim/can_bus.hpp"
#include "udssim/clock.hpp"

namespace udssim {

class LoggingBus : public CanBus {
public:
    // `epoch` is added to the clock so that timestamps look like real ones (the clock itself starts at an arbitrary value).
    LoggingBus(std::unique_ptr<CanBus> inner, std::ostream& out, const Clock& clock, std::string iface,
               double epoch = 1700000000.0);
    SendResult send(const CanFrame& frame) override;
    bool receive(CanFrame& frame) override;
    void wait(unsigned timeout_ms) override { inner_->wait(timeout_ms); }

private:
    void log(const CanFrame& f);
    std::unique_ptr<CanBus> inner_;
    std::ostream& out_;
    const Clock& clock_;
    std::string iface_;
    double epoch_;
    uint32_t start_;
};

}  // namespace udssim
