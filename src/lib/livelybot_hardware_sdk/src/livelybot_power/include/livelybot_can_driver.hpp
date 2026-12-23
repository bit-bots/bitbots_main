#pragma once

#include <linux/can.h>

#include <atomic>
#include <functional>
#include <string>
#include <thread>

namespace livelybot_can
{
/**
 * Minimal SocketCAN (raw, classic CAN) driver.
 *
 * The constructor throws std::system_error if the interface does not exist or
 * the socket cannot be bound, so callers never end up holding a closed fd.
 */
class CAN_Driver
{
public:
    using Callback = std::function<void(const can_frame &)>;

    explicit CAN_Driver(const std::string &can_dev);
    ~CAN_Driver();

    CAN_Driver(const CAN_Driver &) = delete;
    CAN_Driver &operator=(const CAN_Driver &) = delete;

    /** Start the receive thread. The callback runs on that thread. */
    void start_callback(Callback callback);

    /** Send one classic CAN frame. Returns false (and logs) on failure. */
    bool send(canid_t can_id, const unsigned char *data, unsigned char len);

private:
    void receive_loop(Callback callback);

    std::string can_dev_;
    int can_socket_ = -1;
    std::atomic<bool> run_flag_{false};
    std::thread receive_thread_;
};
}  // namespace livelybot_can
