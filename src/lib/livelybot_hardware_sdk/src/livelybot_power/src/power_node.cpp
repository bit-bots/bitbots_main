#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include "livelybot_msg/msg/power_switch.hpp"
#include "livelybot_msg/msg/power_detect.hpp"
#include "livelybot_can_driver.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr const char *CAN_DEVICE_NAME = "can0";

// CAN ID = dev_addr << 7 | data_type << 1 | append_flag
constexpr uint8_t BMS_ADDR = 0x06;
constexpr uint8_t POWER_SWITCH_ADDR = 0x07;
constexpr uint8_t ORANGEPI_ADDR = 0x01;

// The BMS sends its status frame at ~15 Hz.
constexpr auto BMS_TIMEOUT = 2s;

float le_int16_scaled(const uint8_t *p)
{
    return static_cast<float>(static_cast<int16_t>(p[0] | (p[1] << 8))) / 100.0f;
}
}  // namespace

class PowerNode : public rclcpp::Node
{
public:
    PowerNode() : Node("power_node")
    {
        battery_volt_pub_ = create_publisher<std_msgs::msg::Float32>("battery_voltage", 1);
        battery_curr_pub_ = create_publisher<std_msgs::msg::Float32>("battery_current", 1);
        battery_temp_pub_ = create_publisher<std_msgs::msg::Float32>("battery_temperature", 1);
        battery_level_pub_ = create_publisher<std_msgs::msg::UInt8>("battery_level", 1);
        bms_error_pub_ = create_publisher<std_msgs::msg::Int8>("bms_error", 1);
        power_switch_pub_ = create_publisher<livelybot_msg::msg::PowerSwitch>("power_switch_state", 1);
        power_detect_pub_ = create_publisher<livelybot_msg::msg::PowerDetect>("power_detect_state", 1);

        power_switch_sub_ = create_subscription<livelybot_msg::msg::PowerSwitch>(
            "power_switch_control", 1,
            [this](livelybot_msg::msg::PowerSwitch::ConstSharedPtr msg) { on_switch_cmd(*msg); });

        bms_watchdog_ = create_wall_timer(1s, [this] { check_bms_alive(); });

        // Throws if can0 does not exist; created last so it is destroyed first
        // (its receive thread uses the publishers above).
        can_ = std::make_unique<livelybot_can::CAN_Driver>(CAN_DEVICE_NAME);
        can_->start_callback([this](const can_frame &frame) { on_frame(frame); });

        RCLCPP_INFO(get_logger(), "Power node started, listening on %s", CAN_DEVICE_NAME);
    }

private:
    void on_frame(const can_frame &frame)
    {
        if (frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG))
            return;
        const uint8_t dev_addr = (frame.can_id >> 7) & 0x0F;
        const uint8_t data_type = (frame.can_id >> 1) & 0x3F;
        const bool append_flag = frame.can_id & 0x01;
        const uint8_t *d = frame.data;
        const uint8_t len = frame.can_dlc;

        if (append_flag)
            return;

        if (dev_addr == BMS_ADDR && data_type == 0x01 && len >= 7)
        {
            last_bms_status_ns_ = now().nanoseconds();
            std_msgs::msg::Float32 msg;
            msg.data = le_int16_scaled(&d[0]);
            battery_volt_pub_->publish(msg);
            msg.data = le_int16_scaled(&d[2]);
            battery_curr_pub_->publish(msg);
            msg.data = le_int16_scaled(&d[4]);  // scale unconfirmed, see vendor SDK
            battery_temp_pub_->publish(msg);
            std_msgs::msg::UInt8 level;
            level.data = d[6];  // state of charge in percent
            battery_level_pub_->publish(level);
        }
        else if (dev_addr == BMS_ADDR && data_type == 0x02 && len >= 1)
        {
            std_msgs::msg::Int8 msg;
            msg.data = static_cast<int8_t>(d[0]);
            bms_error_pub_->publish(msg);
        }
        else if (dev_addr == POWER_SWITCH_ADDR && data_type == 0x01 && len >= 4)
        {
            livelybot_msg::msg::PowerDetect msg;
            msg.voltage = le_int16_scaled(&d[0]);
            msg.current = le_int16_scaled(&d[2]);
            msg.power = msg.voltage * msg.current;
            power_detect_pub_->publish(msg);
        }
        else if (dev_addr == POWER_SWITCH_ADDR && data_type == 0x02 && len >= 2)
        {
            livelybot_msg::msg::PowerSwitch msg;
            msg.control_switch = d[0];
            msg.power_switch = d[1];
            power_switch_pub_->publish(msg);
        }
    }

    /** Forward switch commands to the power board. 0 switches the rail OFF. */
    void on_switch_cmd(const livelybot_msg::msg::PowerSwitch &msg)
    {
        const canid_t can_id = (ORANGEPI_ADDR << 7) | (1 << 1) | 0;
        const uint8_t data[2] = {msg.control_switch, msg.power_switch};
        if (!can_->send(can_id, data, 2))
            RCLCPP_ERROR(get_logger(), "Failed to send power switch command on %s", CAN_DEVICE_NAME);
    }

    void check_bms_alive()
    {
        const int64_t last = last_bms_status_ns_;
        if (last == 0 || now().nanoseconds() - last > std::chrono::nanoseconds(BMS_TIMEOUT).count())
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                                 "No BMS status frame on %s for >%lds, is the interface up (ip -d link show %s)?",
                                 CAN_DEVICE_NAME, static_cast<long>(BMS_TIMEOUT.count()), CAN_DEVICE_NAME);
    }

    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr battery_volt_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr battery_curr_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr battery_temp_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr battery_level_pub_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr bms_error_pub_;
    rclcpp::Publisher<livelybot_msg::msg::PowerSwitch>::SharedPtr power_switch_pub_;
    rclcpp::Publisher<livelybot_msg::msg::PowerDetect>::SharedPtr power_detect_pub_;
    rclcpp::Subscription<livelybot_msg::msg::PowerSwitch>::SharedPtr power_switch_sub_;
    rclcpp::TimerBase::SharedPtr bms_watchdog_;
    std::atomic<int64_t> last_bms_status_ns_{0};
    std::unique_ptr<livelybot_can::CAN_Driver> can_;  // must stay last, see constructor
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int ret = 0;
    {
        // All ROS entities must be destroyed before rclcpp::shutdown(). If they outlive
        // main(), rmw_zenoh closes its session from atexit() and libzenohc aborts.
        std::shared_ptr<PowerNode> node;
        try
        {
            node = std::make_shared<PowerNode>();
        }
        catch (const std::exception &e)
        {
            RCLCPP_FATAL(rclcpp::get_logger("power_node"), "%s", e.what());
            ret = 1;
        }
        if (node)
            rclcpp::spin(node);
    }
    rclcpp::shutdown();
    return ret;
}
