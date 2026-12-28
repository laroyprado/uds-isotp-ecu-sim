#pragma once
// An in-memory CAN bus. Every endpoint sees the frames sent by all the others (like a real bus, a
// node does not receive its own frames). Thread safe, so an ECU and a tester can run in two threads.
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "udssim/can_bus.hpp"

namespace udssim {

class VirtualBus {
public:
    // realtime = false: wait() returns at once (used with a ManualClock in tests).
    explicit VirtualBus(bool realtime = true, size_t queue_limit = 4096);
    ~VirtualBus();
    VirtualBus(const VirtualBus&) = delete;
    VirtualBus& operator=(const VirtualBus&) = delete;

    // The returned endpoint must not outlive the bus.
    std::unique_ptr<CanBus> connect(const std::string& name);

    // Called for every frame put on the bus, with the name of the sender (for logging).
    using Tap = std::function<void(const CanFrame&, const std::string& from)>;
    void set_tap(Tap tap);

    size_t frames_on_bus() const;
    size_t dropped_on_overflow() const;

private:
    class Endpoint;
    friend class Endpoint;
    void broadcast(const Endpoint* from, const CanFrame& f);

    bool realtime_;
    size_t limit_;
    mutable std::mutex m_;
    std::vector<Endpoint*> endpoints_;
    Tap tap_;
    size_t frames_ = 0, dropped_ = 0;
};

}  // namespace udssim
