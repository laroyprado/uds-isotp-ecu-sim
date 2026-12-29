#include "udssim/signals.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace udssim {

int64_t Signal::to_raw(double physical) const {
    double r = std::round((physical - offset) / factor);
    double lo, hi;
    if (is_signed) {
        lo = -std::ldexp(1.0, static_cast<int>(length) - 1);
        hi = std::ldexp(1.0, static_cast<int>(length) - 1) - 1;
    } else {
        lo = 0;
        hi = std::ldexp(1.0, static_cast<int>(length)) - 1;
    }
    return static_cast<int64_t>(std::min(hi, std::max(lo, r)));
}

double Signal::to_physical(int64_t raw) const { return static_cast<double>(raw) * factor + offset; }

static bool valid_name(const std::string& n) {
    if (n.empty()) return false;
    return std::all_of(n.begin(), n.end(), [](char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; });
}

size_t SignalTable::load(std::istream& in, std::vector<std::string>& errors) {
    size_t loaded = 0;
    std::string line;
    int lineno = 0;
    while (std::getline(in, line)) {
        ++lineno;
        if (auto h = line.find('#'); h != std::string::npos) line.erase(h);
        std::istringstream ss(line);
        Signal s;
        std::string id_text, sign;
        if (!(ss >> s.name)) continue;
        auto fail = [&](const char* why) { errors.push_back("line " + std::to_string(lineno) + ": " + why); };
        if (!(ss >> id_text >> s.start_bit >> s.length >> sign >> s.factor >> s.offset)) {
            fail("expected: name id start_bit length u|s factor offset [unit]");
            continue;
        }
        ss >> s.unit;
        char* end = nullptr;
        unsigned long id = std::strtoul(id_text.c_str(), &end, 16);
        if (!valid_name(s.name)) { fail("bad signal name"); continue; }
        if (id_text.empty() || *end != '\0' || id > 0x1FFFFFFFul) { fail("bad id"); continue; }
        if (sign != "u" && sign != "s") { fail("sign must be u or s"); continue; }
        if (s.length == 0 || s.length > 32 || s.start_bit + s.length > 64) { fail("signal does not fit in 8 bytes (or is longer than 32 bits)"); continue; }
        if (s.factor == 0.0) { fail("factor must not be 0"); continue; }
        s.id = static_cast<uint32_t>(id);
        s.is_signed = sign == "s";
        add(std::move(s));
        ++loaded;
    }
    return loaded;
}

void SignalTable::add(Signal s) { signals_.push_back(std::move(s)); }

const Signal* SignalTable::find(const std::string& name) const {
    for (const Signal& s : signals_) if (s.name == name) return &s;
    return nullptr;
}

std::vector<CanFrame> SignalTable::encode(const std::map<std::string, double>& values) const {
    std::map<uint32_t, std::pair<uint64_t, unsigned>> frames;  // id -> packed bits, used bits
    for (const Signal& s : signals_) {
        auto it = values.find(s.name);
        double phys = it == values.end() ? 0.0 : it->second;
        uint64_t raw = static_cast<uint64_t>(s.to_raw(phys));
        if (s.length < 64) raw &= (uint64_t{1} << s.length) - 1;
        auto& f = frames[s.id];
        f.first |= raw << s.start_bit;
        f.second = std::max(f.second, s.start_bit + s.length);
    }
    std::vector<CanFrame> out;
    for (auto& [id, f] : frames) {
        CanFrame c;
        c.id = id;
        c.extended = id > 0x7FF;
        c.dlc = static_cast<uint8_t>((f.second + 7) / 8);
        for (unsigned i = 0; i < c.dlc; ++i) c.data[i] = static_cast<uint8_t>(f.first >> (8 * i));
        out.push_back(c);
    }
    return out;
}

std::vector<uint8_t> SignalTable::raw_bytes(const Signal& s, double physical) const {
    uint64_t raw = static_cast<uint64_t>(s.to_raw(physical));
    unsigned n = (s.length + 7) / 8;
    std::vector<uint8_t> out(n);
    for (unsigned i = 0; i < n; ++i) out[n - 1 - i] = static_cast<uint8_t>(raw >> (8 * i));
    return out;
}

const char* default_signals_text() {
    return "# name          id     start len sign factor offset unit\n"
           "engine_rpm      0x100  0     16  u    0.25   0      rpm\n"
           "coolant_temp    0x101  0     8   u    1      -40    C\n"
           "vehicle_speed   0x102  0     8   u    1      0      km/h\n";
}

}  // namespace udssim
