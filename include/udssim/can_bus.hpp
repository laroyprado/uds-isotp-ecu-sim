#pragma once
// What the ECU simulator and the client need from a CAN bus. Implementations: VirtualBus (in memory,
// works everywhere), SocketCanBus (Linux), and decorators (FaultInjector, LoggingBus).
#include "udssim/can_frame.hpp"

namespace udssim {

enum class SendResult { Ok, Busy, Error };

class CanBus {
public:
    virtual ~CanBus() = default;
    // Puts a frame on the bus. Busy means "try again later" (transmit queue full).
    virtual SendResult send(const CanFrame& frame) = 0;
    // Non-blocking: returns false when nothing is waiting.
    virtual bool receive(CanFrame& frame) = 0;
    // Blocks up to `timeout_ms` or until a frame arrives, whichever is first (it may return early).
    // Buses that run on simulated time do nothing here.
    virtual void wait(unsigned timeout_ms) = 0;
};

}  // namespace udssim
