#pragma once
// UDS (ISO 14229-1) constants and small helpers shared by the ECU simulator and the client.
#include <cstdint>
#include <string>
#include <vector>

namespace udssim {

struct Dtc {
    uint32_t code = 0;     // 3 bytes, see uds::parse_dtc
    uint8_t status = 0;    // ISO 14229-1 status byte: bit0 testFailed, bit3 confirmed, bit7 warning lamp, ...
};

}  // namespace udssim

namespace udssim::uds {

namespace sid {
constexpr uint8_t DiagnosticSessionControl = 0x10;
constexpr uint8_t EcuReset = 0x11;
constexpr uint8_t ClearDiagnosticInformation = 0x14;
constexpr uint8_t ReadDtcInformation = 0x19;
constexpr uint8_t ReadDataByIdentifier = 0x22;
constexpr uint8_t SecurityAccess = 0x27;
constexpr uint8_t WriteDataByIdentifier = 0x2E;
constexpr uint8_t TesterPresent = 0x3E;
constexpr uint8_t NegativeResponse = 0x7F;
constexpr uint8_t positive(uint8_t request_sid) { return static_cast<uint8_t>(request_sid + 0x40); }
}  // namespace sid

namespace nrc {
constexpr uint8_t GeneralReject = 0x10;
constexpr uint8_t ServiceNotSupported = 0x11;
constexpr uint8_t SubFunctionNotSupported = 0x12;
constexpr uint8_t IncorrectMessageLengthOrInvalidFormat = 0x13;
constexpr uint8_t ResponseTooLong = 0x14;
constexpr uint8_t BusyRepeatRequest = 0x21;
constexpr uint8_t ConditionsNotCorrect = 0x22;
constexpr uint8_t RequestSequenceError = 0x24;
constexpr uint8_t RequestOutOfRange = 0x31;
constexpr uint8_t SecurityAccessDenied = 0x33;
constexpr uint8_t InvalidKey = 0x35;
constexpr uint8_t ExceededNumberOfAttempts = 0x36;
constexpr uint8_t RequiredTimeDelayNotExpired = 0x37;
constexpr uint8_t GeneralProgrammingFailure = 0x72;
constexpr uint8_t ResponsePending = 0x78;
constexpr uint8_t SubFunctionNotSupportedInActiveSession = 0x7E;
constexpr uint8_t ServiceNotSupportedInActiveSession = 0x7F;
}  // namespace nrc

enum class Session : uint8_t { Default = 0x01, Programming = 0x02, Extended = 0x03 };

const char* service_name(uint8_t sid);   // "ReadDataByIdentifier"; "unknown" for others
const char* nrc_name(uint8_t code);
const char* session_name(uint8_t session);

// 3-byte DTC (high, middle, low = failure type) as the usual "P0217-00" text.
std::string dtc_to_string(uint32_t dtc);
// "P0217" or "P0217-1A" -> 3-byte DTC; returns false if the text is not valid.
bool parse_dtc(const std::string& text, uint32_t& dtc);

// Seed -> key of the demo security access. NOT a secret and NOT secure: it only shows the sequence.
uint32_t compute_key(uint32_t seed);

std::string to_hex(const uint8_t* data, size_t len);
inline std::string to_hex(const std::vector<uint8_t>& v) { return to_hex(v.data(), v.size()); }
// "22 F1 90", "22F190" or "0x22,0xF1,0x90" -> bytes; false on a non-hex character or an odd digit count.
bool parse_hex(const std::string& text, std::vector<uint8_t>& out);

}  // namespace udssim::uds
