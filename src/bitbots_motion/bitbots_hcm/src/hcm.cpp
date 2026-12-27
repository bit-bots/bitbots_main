#include <pybind11/embed.h>

#include <atomic>
#include <bitbots_msgs/msg/animation.hpp>
#include <bitbots_msgs/msg/joint_command.hpp>
#include <bitbots_msgs/msg/robot_control_state.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <chrono>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <iostream>
#include <rclcpp/experimental/executors/events_executor/events_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros2_python_extension/serialization.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/header.hpp>
#include <thread>

using std::placeholders::_1;
namespace py = pybind11;
namespace bitbots_hcm {

class HCM_CPP : public rclcpp::Node {
 public:
  explicit HCM_CPP()
      : Node("hcm_cpp",
             rclcpp::NodeOptions().allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(
                 true)) {
    // These are provided by the launch and not in the yaml file therefore we need to handle them separately
    bool use_sim_time, simulation_active, visualization_active;
    this->get_parameter("use_sim_time", use_sim_time);
    this->get_parameter("simulation_active", simulation_active);
    this->get_parameter("visualization_active", visualization_active);

    // Initialize HCM logic
    // Import Python module
    // "from bitbots_hcm.humanoid_control_module import HardwareControlManager"
    auto hcm_module = py::module::import("bitbots_hcm.humanoid_control_module");

    // Create HCM object
    // hcm = HardwareControlManager()
    hcm_py_ = hcm_module.attr("HardwareControlManager")(use_sim_time, simulation_active, visualization_active);

    // Create publishers
    pub_controller_command_ = this->create_publisher<bitbots_msgs::msg::JointCommand>("joint_command", 1);
    pub_robot_state_ = this->create_publisher<bitbots_msgs::msg::RobotControlState>("robot_state", 1);

    // Create subscribers for goals
    anim_sub_ = this->create_subscription<bitbots_msgs::msg::Animation>(
        "animation", 1, std::bind(&HCM_CPP::animation_callback, this, _1));
    head_sub_ = this->create_subscription<bitbots_msgs::msg::JointCommand>(
        "head_motor_goals", 1, std::bind(&HCM_CPP::head_goal_callback, this, _1));
    record_sub_ = this->create_subscription<bitbots_msgs::msg::JointCommand>(
        "record_motor_goals", 1, std::bind(&HCM_CPP::record_goal_callback, this, _1));
    walk_sub_ = this->create_subscription<bitbots_msgs::msg::JointCommand>(
        "walking_motor_goals", 1, std::bind(&HCM_CPP::walking_goal_callback, this, _1));
    kick_sub_ = this->create_subscription<bitbots_msgs::msg::JointCommand>(
        "kick_motor_goals", 1, std::bind(&HCM_CPP::kick_goal_callback, this, _1));
    getup_sub_ = this->create_subscription<bitbots_msgs::msg::JointCommand>(
        "getup_motor_goals", 1, std::bind(&HCM_CPP::getup_goal_callback, this, _1));

    // Create subscriber for high frequency sensor data
    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 1, std::bind(&HCM_CPP::joint_state_callback, this, _1), high_hz_sub_options());
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "imu/data", 1, std::bind(&HCM_CPP::imu_callback, this, _1), high_hz_sub_options());
  }

  rclcpp::SubscriptionOptions high_hz_sub_options() {
    // Setup a MutuallyExclusive callback group for each high frequency
    // subscription so that they don't block each other
    rclcpp::SubscriptionOptions options;
    options.callback_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    return options;
  }

  void animation_callback(bitbots_msgs::msg::Animation msg) {
    // The animation server is sending us goal positions for the next keyframe
    last_animation_goal_time_ = msg.joint_command.header.stamp;
    animation_goal_time_dirty_.store(true, std::memory_order_release);

    // Forward joint positions to motors if there are any and we're in the right state
    // The right state is either one of the animation robot control states or if the animation is from the HCM
    if (msg.joint_command.positions.size() > 0 and
        ((current_state_ == bitbots_msgs::msg::RobotControlState::ANIMATION_RUNNING or
          current_state_ == bitbots_msgs::msg::RobotControlState::RECORD) or
         msg.from_hcm)) {
      // We can forward the animation goal to the motors
      pub_controller_command_->publish(msg.joint_command);
    }
  }

  void head_goal_callback(const bitbots_msgs::msg::JointCommand msg) {
    // Also forwarded while kicking, so the head can track the ball during a kick.
    // The kick policies do not command the head joints, so the goals do not conflict.
    if (current_state_ == bitbots_msgs::msg::RobotControlState::CONTROLLABLE ||
        current_state_ == bitbots_msgs::msg::RobotControlState::WALKING ||
        current_state_ == bitbots_msgs::msg::RobotControlState::KICKING) {
      pub_controller_command_->publish(msg);
    }
  }

  void record_goal_callback(const bitbots_msgs::msg::JointCommand msg) {
    if (msg.joint_names.size() == 0 && current_state_ == bitbots_msgs::msg::RobotControlState::RECORD) {
      pub_controller_command_->publish(msg);
    }
  }

  void walking_goal_callback(bitbots_msgs::msg::JointCommand msg) {
    last_walking_time_ = msg.header.stamp;
    walking_time_dirty_.store(true, std::memory_order_release);

    // Detect significant motion: any joint moved more than the threshold relative to the previous walk command
    if (last_walk_command_ && msg.positions.size() == last_walk_command_->positions.size()) {
      for (size_t i = 0; i < msg.positions.size(); ++i) {
        if (std::abs(msg.positions[i] - last_walk_command_->positions[i]) > significant_motion_threshold_) {
          last_significant_walk_motion_time_ = msg.header.stamp;
          significant_walk_motion_time_dirty_.store(true, std::memory_order_release);
          break;
        }
      }
    }
    last_walk_command_ = msg;

    if (current_state_ == bitbots_msgs::msg::RobotControlState::CONTROLLABLE ||
        current_state_ == bitbots_msgs::msg::RobotControlState::WALKING) {
      pub_controller_command_->publish(msg);
    }
  }

  void kick_goal_callback(bitbots_msgs::msg::JointCommand msg) {
    // The kick is sending us joint goals; remember when the last one arrived so
    // the DSD (RecentKickGoals) can tell whether a kick is currently active.
    last_kick_goal_time_ = msg.header.stamp;
    kick_goal_time_dirty_.store(true, std::memory_order_release);

    // Forward the kick goal to the motors if we are in a state that allows it.
    // CONTROLLABLE lets the first goal through (which then transitions us to
    // KICKING), and KICKING keeps the following goals flowing.

    if (current_state_ == bitbots_msgs::msg::RobotControlState::CONTROLLABLE ||
        current_state_ == bitbots_msgs::msg::RobotControlState::KICKING) {
      pub_controller_command_->publish(msg);
    }
  }

  void getup_goal_callback(const bitbots_msgs::msg::JointCommand msg) {
    // Forward the RL getup policy's motor goals only while the robot is getting
    // up. The state-based gate is the joint mutex that keeps the getup policy
    // from fighting walking/head/animation goals (which forward in other states).
    if (current_state_ == bitbots_msgs::msg::RobotControlState::GETTING_UP) {
      pub_controller_command_->publish(msg);
    }
  }

  void joint_state_callback(sensor_msgs::msg::JointState msg) {
    current_joint_state_ = msg;
    joint_state_dirty_.store(true, std::memory_order_release);
  }

  void imu_callback(sensor_msgs::msg::Imu msg) {
    current_imu_ = msg;
    imu_dirty_.store(true, std::memory_order_release);
  }

  void tick() {
    // Performs one tick of the HCM DSD

    // Only serialize and push inputs that actually changed since the previous tick
    if (imu_dirty_.exchange(false, std::memory_order_acq_rel) && current_imu_) {
      hcm_py_.attr("set_imu")(ros2_python_extension::toPython(current_imu_.value()));
    }
    if (joint_state_dirty_.exchange(false, std::memory_order_acq_rel) && current_joint_state_) {
      hcm_py_.attr("set_current_joint_state")(
          ros2_python_extension::toPython<sensor_msgs::msg::JointState>(current_joint_state_.value()));
    }
    if (walking_time_dirty_.exchange(false, std::memory_order_acq_rel) && last_walking_time_) {
      hcm_py_.attr("set_last_walking_goal_time")(
          ros2_python_extension::toPython<builtin_interfaces::msg::Time>(last_walking_time_.value()));
    }
    if (significant_walk_motion_time_dirty_.exchange(false, std::memory_order_acq_rel) &&
        last_significant_walk_motion_time_) {
      hcm_py_.attr("set_last_significant_walk_motion_time")(
          ros2_python_extension::toPython<builtin_interfaces::msg::Time>(last_significant_walk_motion_time_.value()));
    }
    if (animation_goal_time_dirty_.exchange(false, std::memory_order_acq_rel) && last_animation_goal_time_) {
      hcm_py_.attr("set_last_animation_goal_time")(
          ros2_python_extension::toPython<builtin_interfaces::msg::Time>(last_animation_goal_time_.value()));
    }
    if (kick_goal_time_dirty_.exchange(false, std::memory_order_acq_rel) && last_kick_goal_time_) {
      hcm_py_.attr("set_last_kick_goal_time")(
          ros2_python_extension::toPython<builtin_interfaces::msg::Time>(last_kick_goal_time_.value()));
    }

    // Run HCM Python DSD code
    hcm_py_.attr("tick")();

    // Pull the current robot state from the python module
    // It is used to perform the joint mutex
    py::object result = hcm_py_.attr("get_state")();
    current_state_ = result.cast<int>();

    // Publish current robot state
    bitbots_msgs::msg::RobotControlState state_msg = bitbots_msgs::msg::RobotControlState();
    state_msg.state = current_state_;
    pub_robot_state_->publish(state_msg);
  }

 private:
  // Python interpreter
  py::scoped_interpreter python_;
  // Python hcm module
  py::object hcm_py_;
  // The current robot state
  int current_state_ = bitbots_msgs::msg::RobotControlState::STARTUP;

  // Sensor states
  std::optional<sensor_msgs::msg::Imu> current_imu_;
  std::optional<sensor_msgs::msg::JointState> current_joint_state_;

  // Walking state
  double significant_motion_threshold_ = 0.5 * M_PI / 180.0;  // default to 0.5 degrees in radians
  std::optional<builtin_interfaces::msg::Time> last_walking_time_;
  std::optional<builtin_interfaces::msg::Time> last_significant_walk_motion_time_;
  std::optional<bitbots_msgs::msg::JointCommand> last_walk_command_;

  // Animation states
  std::optional<builtin_interfaces::msg::Time> last_animation_goal_time_;

  // Kicking states
  std::optional<builtin_interfaces::msg::Time> last_kick_goal_time_;

  // Dirty flags to avoid redundant CDR serialization into Python on unchanged inputs
  std::atomic<bool> imu_dirty_{false};
  std::atomic<bool> joint_state_dirty_{false};
  std::atomic<bool> walking_time_dirty_{false};
  std::atomic<bool> significant_walk_motion_time_dirty_{false};
  std::atomic<bool> animation_goal_time_dirty_{false};
  std::atomic<bool> kick_goal_time_dirty_{false};

  // Publishers
  rclcpp::Publisher<bitbots_msgs::msg::JointCommand>::SharedPtr pub_controller_command_;
  rclcpp::Publisher<bitbots_msgs::msg::RobotControlState>::SharedPtr pub_robot_state_;

  // Subscribers
  rclcpp::Subscription<bitbots_msgs::msg::Animation>::SharedPtr anim_sub_;
  rclcpp::Subscription<bitbots_msgs::msg::JointCommand>::SharedPtr head_sub_;
  rclcpp::Subscription<bitbots_msgs::msg::JointCommand>::SharedPtr record_sub_;
  rclcpp::Subscription<bitbots_msgs::msg::JointCommand>::SharedPtr walk_sub_;
  rclcpp::Subscription<bitbots_msgs::msg::JointCommand>::SharedPtr kick_sub_;
  rclcpp::Subscription<bitbots_msgs::msg::JointCommand>::SharedPtr getup_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};
}  // namespace bitbots_hcm

void thread_spin(rclcpp::experimental::executors::EventsExecutor::SharedPtr executor) { executor->spin(); }

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<bitbots_hcm::HCM_CPP>();

  rclcpp::experimental::executors::EventsExecutor::SharedPtr exec =
      std::make_shared<rclcpp::experimental::executors::EventsExecutor>();
  exec->add_node(node);
  std::thread thread_obj(thread_spin, exec);

  auto last_time = node->get_clock()->now();
  rclcpp::Rate rate(100.0, node->get_clock());
  while (rclcpp::ok()) {
    auto current_time = node->get_clock()->now();
    // Skip ticking before /clock starts (t=0) and avoid a duplicate tick at the
    // same timestamp when rclcpp::Rate resets after a sim-time jump.
    if (current_time > last_time) {
      last_time = current_time;
      node->tick();
    }
    // Pace on the node's clock (sim time in simulation, wall time on hardware)
    // while accounting for tick() execution time.
    rate.sleep();
  }
  // Join the thread
  thread_obj.join();

  rclcpp::shutdown();
}
