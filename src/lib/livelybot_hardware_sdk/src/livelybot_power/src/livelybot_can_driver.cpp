#include "livelybot_can_driver.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <system_error>

using namespace livelybot_can;

CAN_Driver::CAN_Driver(const std::string &can_dev) : can_dev_(can_dev)
{
    can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (can_socket_ < 0)
        throw std::system_error(errno, std::generic_category(), "socket(PF_CAN)");

    ifreq ifr{};
    std::strncpy(ifr.ifr_name, can_dev_.c_str(), IFNAMSIZ - 1);
    sockaddr_can addr{};
    addr.can_family = AF_CAN;

    if (ioctl(can_socket_, SIOCGIFINDEX, &ifr) < 0 ||
        (addr.can_ifindex = ifr.ifr_ifindex,
         bind(can_socket_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0))
    {
        const int err = errno;
        close(can_socket_);
        can_socket_ = -1;
        throw std::system_error(err, std::generic_category(), "CAN interface '" + can_dev_ + "' unavailable");
    }

    // Lets the receive loop re-check run_flag_ so the destructor's join() returns.
    timeval tv{0, 200 * 1000};
    setsockopt(can_socket_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
}

CAN_Driver::~CAN_Driver()
{
    run_flag_ = false;
    if (receive_thread_.joinable())
        receive_thread_.join();
    if (can_socket_ >= 0)
        close(can_socket_);
}

void CAN_Driver::start_callback(Callback callback)
{
    run_flag_ = true;
    receive_thread_ = std::thread(&CAN_Driver::receive_loop, this, std::move(callback));
}

void CAN_Driver::receive_loop(Callback callback)
{
    bool reported = false;
    while (run_flag_)
    {
        can_frame frame{};
        const ssize_t n = read(can_socket_, &frame, sizeof(frame));
        if (n == static_cast<ssize_t>(sizeof(frame)))
        {
            reported = false;
            callback(frame);
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
            continue;  // timeout or signal: re-check run_flag_

        // ENETDOWN (link down / not configured), bus-off, ...: keep retrying instead of
        // ending the thread, so the node recovers once the interface comes up.
        if (!reported)
        {
            std::fprintf(stderr, "CAN read on %s failed: %s, retrying\n", can_dev_.c_str(),
                         n < 0 ? std::strerror(errno) : "short read");
            reported = true;
        }
        usleep(500 * 1000);
    }
}

bool CAN_Driver::send(canid_t can_id, const unsigned char *data, unsigned char len)
{
    if (len > CAN_MAX_DLEN)
        return false;
    can_frame frame{};
    frame.can_id = can_id;
    frame.can_dlc = len;
    std::memcpy(frame.data, data, len);

    if (write(can_socket_, &frame, sizeof(frame)) != static_cast<ssize_t>(sizeof(frame)))
    {
        std::perror("CAN send");
        return false;
    }
    return true;
}
