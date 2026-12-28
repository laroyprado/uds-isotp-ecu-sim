#pragma once
// A CanBus decorator that damages the frames this node SENDS: drop, duplicate, delay or corrupt them.
// Rules are evaluated in order; the first one that applies to a frame wins.
#include <deque>
#include <functional>
#include <memory>
#include <vector>

#include "udssim/can_bus.hpp"
#include "udssim/clock.hpp"

namespace udssim {

struct FaultRule {
    enum class Action { Drop, Duplicate, Delay, Corrupt };
    std::function<bool(const CanFrame&)> match;
    Action action = Action::Drop;
    unsigned skip = 0;                // let the first `skip` matching frames through untouched
    unsigned count = 1;               // then apply the action to `count` matching frames
    unsigned delay_ms = 0;            // Delay
    unsigned corrupt_index = 0;       // Corrupt: data[corrupt_index] ^= corrupt_mask
    uint8_t corrupt_mask = 0xFF;
    unsigned matched = 0;             // filled in while running
    unsigned applied = 0;
};

// Matchers
std::function<bool(const CanFrame&)> match_id(uint32_t id);
// ISO-TP frame type in the first data byte: 0 SF, 1 FF, 2 CF, 3 FC. Use id 0 for "any id".
std::function<bool(const CanFrame&)> match_isotp(uint32_t id, unsigned pci_type);

class FaultInjector : public CanBus {
public:
    FaultInjector(std::unique_ptr<CanBus> inner, const Clock& clock);
    size_t add_rule(FaultRule rule);           // returns the index, see rule()
    const FaultRule& rule(size_t i) const { return rules_[i]; }
    void clear_rules();

    SendResult send(const CanFrame& frame) override;
    bool receive(CanFrame& frame) override;
    void wait(unsigned timeout_ms) override;

private:
    void flush_delayed();
    std::unique_ptr<CanBus> inner_;
    const Clock& clock_;
    std::vector<FaultRule> rules_;
    struct Delayed { uint32_t due; CanFrame frame; };
    std::deque<Delayed> delayed_;
};

}  // namespace udssim
