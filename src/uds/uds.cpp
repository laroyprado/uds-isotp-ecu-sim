#include "udssim/uds.hpp"

#include <cctype>
#include <cstdio>

namespace udssim::uds {

const char* service_name(uint8_t s) {
    switch (s) {
    case sid::DiagnosticSessionControl: return "DiagnosticSessionControl";
    case sid::EcuReset: return "ECUReset";
    case sid::ClearDiagnosticInformation: return "ClearDiagnosticInformation";
    case sid::ReadDtcInformation: return "ReadDTCInformation";
    case sid::ReadDataByIdentifier: return "ReadDataByIdentifier";
    case sid::SecurityAccess: return "SecurityAccess";
    case sid::WriteDataByIdentifier: return "WriteDataByIdentifier";
    case sid::TesterPresent: return "TesterPresent";
    }
    return "unknown";
}

const char* nrc_name(uint8_t c) {
    switch (c) {
    case nrc::GeneralReject: return "generalReject";
    case nrc::ServiceNotSupported: return "serviceNotSupported";
    case nrc::SubFunctionNotSupported: return "subFunctionNotSupported";
    case nrc::IncorrectMessageLengthOrInvalidFormat: return "incorrectMessageLengthOrInvalidFormat";
    case nrc::ResponseTooLong: return "responseTooLong";
    case nrc::BusyRepeatRequest: return "busyRepeatRequest";
    case nrc::ConditionsNotCorrect: return "conditionsNotCorrect";
    case nrc::RequestSequenceError: return "requestSequenceError";
    case nrc::RequestOutOfRange: return "requestOutOfRange";
    case nrc::SecurityAccessDenied: return "securityAccessDenied";
    case nrc::InvalidKey: return "invalidKey";
    case nrc::ExceededNumberOfAttempts: return "exceededNumberOfAttempts";
    case nrc::RequiredTimeDelayNotExpired: return "requiredTimeDelayNotExpired";
    case nrc::GeneralProgrammingFailure: return "generalProgrammingFailure";
    case nrc::ResponsePending: return "requestCorrectlyReceived-ResponsePending";
    case nrc::SubFunctionNotSupportedInActiveSession: return "subFunctionNotSupportedInActiveSession";
    case nrc::ServiceNotSupportedInActiveSession: return "serviceNotSupportedInActiveSession";
    }
    return "unknown";
}

const char* session_name(uint8_t s) {
    switch (s) {
    case 1: return "default";
    case 2: return "programming";
    case 3: return "extended";
    }
    return "unknown";
}

std::string dtc_to_string(uint32_t dtc) {
    static const char kind[] = {'P', 'C', 'B', 'U'};
    unsigned b0 = (dtc >> 16) & 0xFF, b1 = (dtc >> 8) & 0xFF, b2 = dtc & 0xFF;
    char buf[16];
    std::snprintf(buf, sizeof buf, "%c%X%X%02X-%02X", kind[b0 >> 6], (b0 >> 4) & 3, b0 & 0x0F, b1, b2);
    return buf;
}

bool parse_dtc(const std::string& t, uint32_t& dtc) {
    if (t.size() != 5 && t.size() != 8) return false;
    int type;
    switch (std::toupper(static_cast<unsigned char>(t[0]))) {
    case 'P': type = 0; break;
    case 'C': type = 1; break;
    case 'B': type = 2; break;
    case 'U': type = 3; break;
    default: return false;
    }
    auto hexv = [](char c) { return std::isxdigit(static_cast<unsigned char>(c)) ? (std::isdigit(static_cast<unsigned char>(c)) ? c - '0' : std::toupper(static_cast<unsigned char>(c)) - 'A' + 10) : -1; };
    int d[4];
    for (int i = 0; i < 4; ++i) { d[i] = hexv(t[1 + i]); if (d[i] < 0) return false; }
    if (d[0] > 3) return false;
    unsigned low = 0;
    if (t.size() == 8) {
        if (t[5] != '-') return false;
        int h = hexv(t[6]), l = hexv(t[7]);
        if (h < 0 || l < 0) return false;
        low = static_cast<unsigned>(h * 16 + l);
    }
    dtc = (static_cast<uint32_t>(type << 6 | d[0] << 4 | d[1]) << 16) | static_cast<uint32_t>(d[2] << 12 | d[3] << 8) | low;
    return true;
}

uint32_t compute_key(uint32_t seed) {
    uint32_t x = seed ^ 0xA5C3E17Bu;
    x = (x << 7) | (x >> 25);
    return x + 0x1357u;
}

std::string to_hex(const uint8_t* d, size_t n) {
    std::string s;
    char b[4];
    for (size_t i = 0; i < n; ++i) {
        std::snprintf(b, sizeof b, i ? " %02X" : "%02X", d[i]);
        s += b;
    }
    return s;
}

bool parse_hex(const std::string& text, std::vector<uint8_t>& out) {
    out.clear();
    int hi = -1;
    for (size_t i = 0; i < text.size(); ++i) {
        char c = text[i];
        if (c == '0' && i + 1 < text.size() && (text[i + 1] == 'x' || text[i + 1] == 'X') && hi < 0) { ++i; continue; }
        if (c == ' ' || c == ',' || c == '\t') {
            if (hi >= 0) return false;  // a lone digit before a separator
            continue;
        }
        int v;
        if (c >= '0' && c <= '9') v = c - '0';
        else if (c >= 'a' && c <= 'f') v = c - 'a' + 10;
        else if (c >= 'A' && c <= 'F') v = c - 'A' + 10;
        else return false;
        if (hi < 0) hi = v;
        else { out.push_back(static_cast<uint8_t>(hi << 4 | v)); hi = -1; }
    }
    return hi < 0;
}

}  // namespace udssim::uds
