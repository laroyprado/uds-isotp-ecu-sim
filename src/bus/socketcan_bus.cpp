#include "udssim/socketcan_bus.hpp"

#include <stdexcept>

#ifdef __linux__
#include <cerrno>
#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace udssim {
namespace {

class SocketCanBus : public CanBus {
public:
    explicit SocketCanBus(const std::string& ifname) {
        fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (fd_ < 0) throw std::runtime_error(std::string("socket(PF_CAN): ") + std::strerror(errno));
        ifreq ifr{};
        std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
        if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
            int e = errno;
            ::close(fd_);
            throw std::runtime_error("interface '" + ifname + "': " + std::strerror(e));
        }
        sockaddr_can addr{};
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof addr) < 0) {
            int e = errno;
            ::close(fd_);
            throw std::runtime_error("bind to '" + ifname + "': " + std::strerror(e));
        }
    }
    ~SocketCanBus() override { ::close(fd_); }

    SendResult send(const CanFrame& f) override {
        can_frame cf{};
        cf.can_id = f.extended ? (f.id & CAN_EFF_MASK) | CAN_EFF_FLAG : (f.id & CAN_SFF_MASK);
        cf.can_dlc = f.dlc;
        std::memcpy(cf.data, f.data.data(), f.dlc);
        ssize_t n = ::write(fd_, &cf, sizeof cf);
        if (n == static_cast<ssize_t>(sizeof cf)) return SendResult::Ok;
        if (n < 0 && (errno == ENOBUFS || errno == EAGAIN)) return SendResult::Busy;
        return SendResult::Error;
    }

    bool receive(CanFrame& f) override {
        for (;;) {
            can_frame cf;
            pollfd p{fd_, POLLIN, 0};
            if (::poll(&p, 1, 0) <= 0) return false;
            ssize_t n = ::read(fd_, &cf, sizeof cf);
            if (n != static_cast<ssize_t>(sizeof cf)) return false;
            if (cf.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) continue;  // remote and error frames are skipped
            f.extended = (cf.can_id & CAN_EFF_FLAG) != 0;
            f.id = cf.can_id & (f.extended ? CAN_EFF_MASK : CAN_SFF_MASK);
            f.dlc = cf.can_dlc > 8 ? 8 : cf.can_dlc;
            f.data.fill(0);
            std::memcpy(f.data.data(), cf.data, f.dlc);
            return true;
        }
    }

    void wait(unsigned timeout_ms) override {
        pollfd p{fd_, POLLIN, 0};
        ::poll(&p, 1, static_cast<int>(timeout_ms));
    }

private:
    int fd_ = -1;
};

}  // namespace

std::unique_ptr<CanBus> open_socketcan(const std::string& ifname) { return std::make_unique<SocketCanBus>(ifname); }

}  // namespace udssim
#else
namespace udssim {
std::unique_ptr<CanBus> open_socketcan(const std::string&) {
    throw std::runtime_error("SocketCAN is only available on Linux; use the virtual bus on this platform");
}
}  // namespace udssim
#endif
