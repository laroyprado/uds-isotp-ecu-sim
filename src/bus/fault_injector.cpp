#include "udssim/fault_injector.hpp"

namespace udssim {

std::function<bool(const CanFrame&)> match_id(uint32_t id) {
    return [id](const CanFrame& f) { return f.id == id; };
}

std::function<bool(const CanFrame&)> match_isotp(uint32_t id, unsigned pci_type) {
    return [id, pci_type](const CanFrame& f) {
        return (id == 0 || f.id == id) && f.dlc > 0 && static_cast<unsigned>(f.data[0] >> 4) == pci_type;
    };
}

FaultInjector::FaultInjector(std::unique_ptr<CanBus> inner, const Clock& clock)
    : inner_(std::move(inner)), clock_(clock) {}

size_t FaultInjector::add_rule(FaultRule rule) {
    rules_.push_back(std::move(rule));
    return rules_.size() - 1;
}

void FaultInjector::clear_rules() { rules_.clear(); }

void FaultInjector::flush_delayed() {
    uint32_t now = clock_.now_ms();
    while (!delayed_.empty() && static_cast<int32_t>(now - delayed_.front().due) >= 0) {
        inner_->send(delayed_.front().frame);
        delayed_.pop_front();
    }
}

SendResult FaultInjector::send(const CanFrame& frame) {
    flush_delayed();
    for (FaultRule& r : rules_) {
        if (!r.match || !r.match(frame)) continue;
        unsigned n = r.matched++;
        if (n < r.skip || n >= r.skip + r.count) continue;
        ++r.applied;
        switch (r.action) {
        case FaultRule::Action::Drop:
            return SendResult::Ok;  // the sender believes it went out
        case FaultRule::Action::Duplicate:
            inner_->send(frame);
            return inner_->send(frame);
        case FaultRule::Action::Delay: {
            // keep the queue ordered by due time
            Delayed d{clock_.now_ms() + r.delay_ms, frame};
            auto it = delayed_.begin();
            while (it != delayed_.end() && static_cast<int32_t>(it->due - d.due) <= 0) ++it;
            delayed_.insert(it, d);
            return SendResult::Ok;
        }
        case FaultRule::Action::Corrupt: {
            CanFrame c = frame;
            if (r.corrupt_index < c.dlc) c.data[r.corrupt_index] ^= r.corrupt_mask;
            return inner_->send(c);
        }
        }
    }
    return inner_->send(frame);
}

bool FaultInjector::receive(CanFrame& frame) {
    flush_delayed();
    return inner_->receive(frame);
}

void FaultInjector::wait(unsigned timeout_ms) {
    inner_->wait(delayed_.empty() ? timeout_ms : 1);
}

}  // namespace udssim
