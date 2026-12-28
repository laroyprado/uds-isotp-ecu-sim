#pragma once
// SocketCAN backend (Linux only): works with real interfaces and with vcan.
#include <memory>
#include <string>

#include "udssim/can_bus.hpp"

namespace udssim {

// Throws std::runtime_error with the reason (no such interface, no permission, ...).
// On platforms other than Linux it always throws.
std::unique_ptr<CanBus> open_socketcan(const std::string& ifname);

}  // namespace udssim
