#pragma once
// One classic CAN data frame (up to 8 bytes). CAN FD and remote frames are not modelled.
#include <array>
#include <cstdint>
#include <initializer_list>
#include <string>

namespace udssim {

struct CanFrame {
    uint32_t id = 0;
    bool extended = false;
    uint8_t dlc = 0;
    std::array<uint8_t, 8> data{};

    CanFrame() = default;
    CanFrame(uint32_t id_, std::initializer_list<uint8_t> bytes, bool ext = false);
    CanFrame(uint32_t id_, const uint8_t* bytes, uint8_t len, bool ext = false);

    bool operator==(const CanFrame& o) const {
        return id == o.id && extended == o.extended && dlc == o.dlc && data == o.data;
    }
};

// "7E0#0322F190": the text format of candump -L, 3 hex digits for 11-bit ids, 8 for 29-bit ids.
std::string to_candump_text(const CanFrame& f);

}  // namespace udssim
