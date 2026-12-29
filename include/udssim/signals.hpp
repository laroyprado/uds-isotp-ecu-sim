#pragma once
// Signal definitions in the same text format cpp-can-gateway reads (examples/signals.cfg there):
//
//   # name        id     start len sign factor offset unit
//   engine_rpm    0x100  0     16  u    0.25   0      rpm
//
// The bits are numbered from the least significant bit of byte 0 (little endian packing, "Intel"
// order), physical = raw * factor + offset. The ECU simulator uses the file to broadcast frames the
// gateway can decode, and to serve the same values over UDS.
#include <cstdint>
#include <istream>
#include <map>
#include <string>
#include <vector>

#include "udssim/can_frame.hpp"

namespace udssim {

struct Signal {
    std::string name;
    uint32_t id = 0;
    unsigned start_bit = 0;
    unsigned length = 0;
    bool is_signed = false;
    double factor = 1.0;
    double offset = 0.0;
    std::string unit;

    int64_t to_raw(double physical) const;   // rounded and clamped to the range of the field
    double to_physical(int64_t raw) const;
};

class SignalTable {
public:
    // Reads a file; lines that do not parse are reported in `errors` and skipped. Returns how many signals were loaded.
    size_t load(std::istream& in, std::vector<std::string>& errors);
    void add(Signal s);

    const std::vector<Signal>& all() const { return signals_; }
    const Signal* find(const std::string& name) const;

    // One frame per CAN id, with every signal of that id filled in from `values` (missing names count as 0).
    std::vector<CanFrame> encode(const std::map<std::string, double>& values) const;
    // Raw value of a signal as it sits in a frame, as big-endian bytes (what a UDS DID carries).
    std::vector<uint8_t> raw_bytes(const Signal& s, double physical) const;

private:
    std::vector<Signal> signals_;
};

// The signals of contract/signals.cfg, built in so the simulator works without a file.
const char* default_signals_text();

}  // namespace udssim
