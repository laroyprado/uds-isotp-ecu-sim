#pragma once
// Time source. The ISO-TP library works on a 32-bit millisecond counter; the simulation can run on
// real time (SteadyClock) or on a clock that only moves when the test says so (ManualClock).
#include <chrono>
#include <cstdint>

namespace udssim {

class Clock {
public:
    virtual ~Clock() = default;
    virtual uint32_t now_ms() const = 0;
};

class SteadyClock : public Clock {
public:
    uint32_t now_ms() const override {
        using namespace std::chrono;
        return static_cast<uint32_t>(duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
    }
};

class ManualClock : public Clock {
public:
    explicit ManualClock(uint32_t start = 1000) : now_(start) {}
    uint32_t now_ms() const override { return now_; }
    void advance(uint32_t ms) { now_ += ms; }

private:
    uint32_t now_;
};

}  // namespace udssim
