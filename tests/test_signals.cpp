// Signal file format (shared with cpp-can-gateway) and frame encoding.
#include "minitest.h"
#include <sstream>

#include "udssim/signals.hpp"

using namespace udssim;

static SignalTable parse(const std::string& text, std::vector<std::string>* errors = nullptr) {
    std::istringstream in(text);
    std::vector<std::string> e;
    SignalTable t;
    t.load(in, errors ? *errors : e);
    return t;
}

static void test_default_signals_parse() {
    std::vector<std::string> err;
    SignalTable t = parse(default_signals_text(), &err);
    CHECK(err.empty());
    CHECK_EQ(t.all().size(), 3);
    const Signal* rpm = t.find("engine_rpm");
    CHECK(rpm != nullptr);
    CHECK_EQ(rpm->id, 0x100);
    CHECK_EQ(rpm->length, 16);
    CHECK(rpm->unit == "rpm");
    CHECK(t.find("nope") == nullptr);
}

static void test_encode_matches_gateway_decoding() {
    // The gateway packs the payload little endian into one integer and shifts/masks per signal.
    SignalTable t = parse("engine_rpm 0x100 0 16 u 0.25 0 rpm\ncoolant 0x101 0 8 u 1 -40 C\n"
                          "flags 0x102 0 1 u 1 0\nlevel 0x102 4 4 u 1 0\n");
    auto frames = t.encode({{"engine_rpm", 2500.0}, {"coolant", 90.0}, {"flags", 1}, {"level", 9}});
    CHECK_EQ(frames.size(), 3);
    CHECK_EQ(frames[0].id, 0x100);
    CHECK_EQ(frames[0].dlc, 2);
    CHECK_EQ(frames[0].data[0], 0x10);      // 10000 = 0x2710, low byte first
    CHECK_EQ(frames[0].data[1], 0x27);
    CHECK_EQ(frames[1].data[0], 130);
    CHECK_EQ(frames[2].dlc, 1);
    CHECK_EQ(frames[2].data[0], 0x91);      // two signals share one frame: bit 0 and bits 4..7
}

static void test_rounding_and_clamping() {
    SignalTable t = parse("a 0x1 0 8 u 1 -40 C\nb 0x2 0 8 s 1 0\nc 0x3 0 16 u 0.25 0 rpm\n");
    const Signal* a = t.find("a");
    CHECK_EQ(a->to_raw(300.0), 255);            // above the range: clamped
    CHECK_EQ(a->to_raw(-100.0), 0);
    CHECK_EQ(a->to_raw(20.4), 60);              // (20.4 + 40) rounds to 60
    const Signal* b = t.find("b");
    CHECK_EQ(b->to_raw(-5.0), -5);
    CHECK_EQ(b->to_raw(-500.0), -128);
    CHECK_EQ(t.encode({{"b", -5.0}})[1].data[0], 0xFB);
    CHECK(t.raw_bytes(*t.find("c"), 2500.0) == std::vector<uint8_t>({0x27, 0x10}));   // DIDs are big endian
    CHECK(t.find("a")->to_physical(130) == 90.0);
}

static void test_bad_lines_are_reported() {
    std::vector<std::string> err;
    SignalTable t = parse("# comment\n\n"
                          "good 0x10 0 8 u 1 0\n"
                          "bad_id 0xZZ 0 8 u 1 0\n"
                          "bad sign 0x10 0 8 x 1 0\n"
                          "too_wide 0x10 60 8 u 1 0\n"
                          "no_factor 0x10 0 8 u 0 0\n"
                          "short 0x10 0 8\n"
                          "bad-name 0x10 0 8 u 1 0\n",
                          &err);
    CHECK_EQ(t.all().size(), 1);
    CHECK_EQ(err.size(), 6);
    CHECK(err[0].find("line 4") == 0);
}

int main() {
    RUN(test_default_signals_parse);
    RUN(test_encode_matches_gateway_decoding);
    RUN(test_rounding_and_clamping);
    RUN(test_bad_lines_are_reported);
    return TEST_REPORT();
}
