#include "udssim/can_frame.hpp"

#include <algorithm>
#include <cstdio>

namespace udssim {

CanFrame::CanFrame(uint32_t id_, std::initializer_list<uint8_t> bytes, bool ext) : id(id_), extended(ext) {
    dlc = static_cast<uint8_t>(std::min<size_t>(bytes.size(), 8));
    std::copy_n(bytes.begin(), dlc, data.begin());
}

CanFrame::CanFrame(uint32_t id_, const uint8_t* bytes, uint8_t len, bool ext) : id(id_), extended(ext) {
    dlc = std::min<uint8_t>(len, 8);
    std::copy_n(bytes, dlc, data.begin());
}

std::string to_candump_text(const CanFrame& f) {
    char buf[40];
    int n = std::snprintf(buf, sizeof buf, f.extended ? "%08X#" : "%03X#", static_cast<unsigned>(f.id));
    std::string s(buf, static_cast<size_t>(n));
    for (uint8_t i = 0; i < f.dlc; ++i) {
        std::snprintf(buf, sizeof buf, "%02X", static_cast<unsigned>(f.data[i]));
        s += buf;
    }
    return s;
}

}  // namespace udssim
