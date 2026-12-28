#include "udssim/virtual_bus.hpp"

#include <algorithm>
#include <chrono>

namespace udssim {

class VirtualBus::Endpoint : public CanBus {
public:
    Endpoint(VirtualBus& bus, std::string name) : bus_(bus), name_(std::move(name)) {}
    ~Endpoint() override {
        std::lock_guard<std::mutex> lk(bus_.m_);
        auto& v = bus_.endpoints_;
        v.erase(std::remove(v.begin(), v.end(), this), v.end());
    }

    SendResult send(const CanFrame& f) override {
        bus_.broadcast(this, f);
        return SendResult::Ok;
    }
    bool receive(CanFrame& f) override {
        std::lock_guard<std::mutex> lk(m_);
        if (q_.empty()) return false;
        f = q_.front();
        q_.pop_front();
        return true;
    }
    void wait(unsigned timeout_ms) override {
        if (!bus_.realtime_) return;
        std::unique_lock<std::mutex> lk(m_);
        cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&] { return !q_.empty(); });
    }
    // returns false when the queue was full (the oldest frame is discarded to make room)
    bool push(const CanFrame& f, size_t limit) {
        bool overflow = false;
        {
            std::lock_guard<std::mutex> lk(m_);
            if (q_.size() >= limit) { q_.pop_front(); overflow = true; }
            q_.push_back(f);
        }
        cv_.notify_one();
        return !overflow;
    }
    const std::string& name() const { return name_; }

private:
    VirtualBus& bus_;
    std::string name_;
    std::mutex m_;
    std::condition_variable cv_;
    std::deque<CanFrame> q_;
};

VirtualBus::VirtualBus(bool realtime, size_t limit) : realtime_(realtime), limit_(limit) {}
VirtualBus::~VirtualBus() = default;

std::unique_ptr<CanBus> VirtualBus::connect(const std::string& name) {
    auto ep = std::make_unique<Endpoint>(*this, name);
    std::lock_guard<std::mutex> lk(m_);
    endpoints_.push_back(ep.get());
    return ep;
}

void VirtualBus::set_tap(Tap tap) {
    std::lock_guard<std::mutex> lk(m_);
    tap_ = std::move(tap);
}

void VirtualBus::broadcast(const Endpoint* from, const CanFrame& f) {
    std::lock_guard<std::mutex> lk(m_);
    ++frames_;
    if (tap_) tap_(f, from->name());
    for (Endpoint* e : endpoints_) {
        if (e == from) continue;
        if (!e->push(f, limit_)) ++dropped_;
    }
}

size_t VirtualBus::frames_on_bus() const {
    std::lock_guard<std::mutex> lk(m_);
    return frames_;
}
size_t VirtualBus::dropped_on_overflow() const {
    std::lock_guard<std::mutex> lk(m_);
    return dropped_;
}

}  // namespace udssim
