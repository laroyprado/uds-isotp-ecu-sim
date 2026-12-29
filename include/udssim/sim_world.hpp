#pragma once
// Everything needed to run an ECU and a tester in one thread on simulated time: a manual clock, a
// virtual bus that never blocks, and a list of things to poll once per simulated millisecond.
#include <functional>
#include <vector>

#include "udssim/clock.hpp"
#include "udssim/virtual_bus.hpp"

namespace udssim {

class SimWorld {
public:
    SimWorld() : bus(false) {}

    ManualClock clock;
    VirtualBus bus;

    void add_poller(std::function<void()> p) { pollers_.push_back(std::move(p)); }

    // Advances simulated time by `ms` milliseconds, polling every registered node after each one.
    void run(unsigned ms) {
        for (unsigned i = 0; i < ms; ++i) {
            clock.advance(1);
            for (auto& p : pollers_) p();
        }
    }
    // What a Client should call while it waits.
    std::function<void()> idle() {
        return [this] { run(1); };
    }

private:
    std::vector<std::function<void()>> pollers_;
};

}  // namespace udssim
