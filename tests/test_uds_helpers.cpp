// Small UDS helpers: hex text, DTC text, names and the demo seed/key function.
#include "minitest.h"
#include "udssim/uds.hpp"

using namespace udssim;

static void test_hex_helpers() {
    std::vector<uint8_t> v;
    CHECK(uds::parse_hex("22 F1 90", v) && v == std::vector<uint8_t>({0x22, 0xF1, 0x90}));
    CHECK(uds::parse_hex("22f190", v) && v.size() == 3);
    CHECK(uds::parse_hex("0x22,0xF1,0x90", v) && v.size() == 3);
    CHECK(uds::parse_hex("", v) && v.empty());
    CHECK(!uds::parse_hex("2", v));
    CHECK(!uds::parse_hex("2 2", v));
    CHECK(!uds::parse_hex("GG", v));
    CHECK(uds::to_hex(std::vector<uint8_t>({1, 0xAB})) == "01 AB");
}

static void test_dtc_text() {
    uint32_t c = 0;
    CHECK(uds::parse_dtc("P0217", c));  CHECK_EQ(c, 0x021700);
    CHECK(uds::parse_dtc("p0217-1A", c)); CHECK_EQ(c, 0x02171A);
    CHECK(uds::parse_dtc("U0100", c));  CHECK_EQ(c, 0xC10000);
    CHECK(uds::parse_dtc("B1234", c));  CHECK_EQ(c, 0x923400);
    CHECK(uds::parse_dtc("C3FFF", c));  CHECK_EQ(c, 0x7FFF00);
    CHECK(!uds::parse_dtc("X0217", c));
    CHECK(!uds::parse_dtc("P4217", c));   // the first digit is 0..3
    CHECK(!uds::parse_dtc("P021", c));
    CHECK(!uds::parse_dtc("P0217_1A", c));
    for (uint32_t code : {0x021700u, 0xC10000u, 0x923400u, 0x7FFF1Au}) {
        uint32_t back = 0;
        CHECK(uds::parse_dtc(uds::dtc_to_string(code), back));
        CHECK_EQ(back, code);
    }
    CHECK(uds::dtc_to_string(0x021700) == "P0217-00");
}

static void test_names_and_key() {
    CHECK(std::string(uds::nrc_name(0x78)).find("Pending") != std::string::npos);
    CHECK(std::string(uds::service_name(0x22)) == "ReadDataByIdentifier");
    CHECK(std::string(uds::service_name(0x99)) == "unknown");
    CHECK(uds::compute_key(0) != 0);
    CHECK(uds::compute_key(1) != uds::compute_key(2));
    CHECK_EQ(uds::sid::positive(0x22), 0x62);
}

int main() {
    RUN(test_hex_helpers);
    RUN(test_dtc_text);
    RUN(test_names_and_key);
    return TEST_REPORT();
}
