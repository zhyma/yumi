#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "yumi_hw/srv/yumi_grasp.hpp"
#include "yumi_rapid_protocol/codec.hpp"
#include "yumi_rapid_protocol/tcp_transport.hpp"

namespace yumi_hw
{
namespace
{

constexpr std::uint16_t kLeftGripper = 1;
constexpr std::uint16_t kRightGripper = 2;

}  // namespace

class YumiGripperNode : public rclcpp::Node
{
public:
  YumiGripperNode()
  : Node("yumi_gripper")
  {
    robot_ip_ = declare_parameter<std::string>("robot_ip", "192.168.125.1");
    state_port_ = checked_port(declare_parameter<int>("state_port", 13002), "state_port");
    command_port_ = checked_port(declare_parameter<int>("command_port", 13000), "command_port");
    connect_timeout_ = checked_duration("connect_timeout_ms", 2000);
    io_timeout_ = checked_duration("io_timeout_ms", 1000);
    publish_period_ = checked_duration("publish_period_ms", 100);
    default_force_ = declare_parameter<double>("grasp_force", 5.0);
    maximum_force_ = declare_parameter<double>("maximum_force", 20.0);
    position_scale_ = declare_parameter<double>("position_scale", 1e-3);
    if (!std::isfinite(default_force_) || !std::isfinite(maximum_force_) ||
      default_force_ < 0.0 || maximum_force_ <= 0.0 || default_force_ > maximum_force_ ||
      !std::isfinite(position_scale_) || position_scale_ <= 0.0)
    {
      throw std::invalid_argument("invalid gripper force or position scale parameter");
    }

    const auto state_topic = declare_parameter<std::string>(
      "joint_state_topic", "/yumi/gripper_states");
    const auto left_topic = declare_parameter<std::string>(
      "left_effort_topic", "/yumi/gripper_l_effort_cmd");
    const auto right_topic = declare_parameter<std::string>(
      "right_effort_topic", "/yumi/gripper_r_effort_cmd");
    const auto grasp_service = declare_parameter<std::string>(
      "grasp_service", "/yumi/yumi_gripper/do_grasp");
    const auto release_service = declare_parameter<std::string>(
      "release_service", "/yumi/yumi_gripper/release_grasp");

    state_publisher_ = create_publisher<sensor_msgs::msg::JointState>(state_topic, 10);
    left_subscription_ = create_subscription<std_msgs::msg::Float64>(
      left_topic, 10, [this](const std_msgs::msg::Float64 & message) {
        send_topic_command(kLeftGripper, message.data);
      });
    right_subscription_ = create_subscription<std_msgs::msg::Float64>(
      right_topic, 10, [this](const std_msgs::msg::Float64 & message) {
        send_topic_command(kRightGripper, message.data);
      });
    grasp_service_ = create_service<yumi_hw::srv::YumiGrasp>(
      grasp_service,
      [this](const std::shared_ptr<yumi_hw::srv::YumiGrasp::Request> request,
      std::shared_ptr<yumi_hw::srv::YumiGrasp::Response>) {
        send_service_command(request->gripper_id, default_force_);
      });
    release_service_ = create_service<yumi_hw::srv::YumiGrasp>(
      release_service,
      [this](const std::shared_ptr<yumi_hw::srv::YumiGrasp::Request> request,
      std::shared_ptr<yumi_hw::srv::YumiGrasp::Response>) {
        send_service_command(request->gripper_id, -default_force_);
      });
    publish_timer_ = create_wall_timer(publish_period_, [this]() {publish_state();});
  }

  ~YumiGripperNode() override
  {
    stop();
  }

  void start()
  {
    state_transport_ = std::make_unique<yumi_rapid_protocol::TcpTransport>();
    command_transport_ = std::make_unique<yumi_rapid_protocol::TcpTransport>();
    try {
      state_transport_->connect(robot_ip_, state_port_, connect_timeout_);
      command_transport_->connect(robot_ip_, command_port_, connect_timeout_);
    } catch (...) {
      state_transport_->close();
      command_transport_->close();
      state_transport_.reset();
      command_transport_.reset();
      throw;
    }
    stop_requested_.store(false);
    connected_.store(true);
    state_thread_ = std::thread(&YumiGripperNode::state_loop, this);
    RCLCPP_INFO(
      get_logger(), "Connected to YuMi grippers at %s (state %u, command %u)",
      robot_ip_.c_str(), state_port_, command_port_);
  }

private:
  static std::uint16_t checked_port(int value, const char * name)
  {
    if (value <= 0 || value > 65535) {
      throw std::invalid_argument(std::string(name) + " must be in 1..65535");
    }
    return static_cast<std::uint16_t>(value);
  }

  std::chrono::milliseconds checked_duration(const char * name, int fallback)
  {
    const int value = declare_parameter<int>(name, fallback);
    if (value <= 0) {
      throw std::invalid_argument(std::string(name) + " must be positive");
    }
    return std::chrono::milliseconds(value);
  }

  void stop() noexcept
  {
    stop_requested_.store(true);
    connected_.store(false);
    if (state_transport_) {
      state_transport_->close();
    }
    if (command_transport_) {
      command_transport_->close();
    }
    if (state_thread_.joinable()) {
      state_thread_.join();
    }
  }

  void state_loop()
  {
    try {
      while (!stop_requested_.load()) {
        const auto state = yumi_rapid_protocol::decode_gripper_state(
          state_transport_->receive_frame(io_timeout_));
        std::lock_guard<std::mutex> lock(state_mutex_);
        left_position_ = state.left;
        right_position_ = state.right;
        last_sequence_ = state.sequence;
        state_valid_ = true;
      }
    } catch (const yumi_rapid_protocol::TimeoutError & error) {
      if (!stop_requested_.load()) {
        RCLCPP_ERROR(get_logger(), "Gripper state timed out: %s", error.what());
      }
    } catch (const std::exception & error) {
      if (!stop_requested_.load()) {
        RCLCPP_ERROR(get_logger(), "Gripper state connection failed: %s", error.what());
      }
    }
    connected_.store(false);
  }

  bool valid_effort(double effort) const
  {
    return std::isfinite(effort) && std::abs(effort) <= maximum_force_;
  }

  void send_topic_command(std::uint16_t gripper, double effort)
  {
    if (!valid_effort(effort)) {
      RCLCPP_ERROR(get_logger(), "Rejecting invalid gripper effort %.6f", effort);
      return;
    }
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (gripper == kLeftGripper) {
      left_command_ = effort;
    } else {
      right_command_ = effort;
    }
    send_command_locked();
  }

  void send_service_command(std::uint16_t gripper, double effort)
  {
    if (gripper != kLeftGripper && gripper != kRightGripper) {
      RCLCPP_ERROR(get_logger(), "Rejecting unknown gripper id %u", gripper);
      return;
    }
    std::lock_guard<std::mutex> lock(command_mutex_);
    // The old service sent zero for the unselected side. Zero semantics still require P11
    // verification, but this removes the old dangerous right-side startup value of 15.
    left_command_ = gripper == kLeftGripper ? effort : 0.0;
    right_command_ = gripper == kRightGripper ? effort : 0.0;
    send_command_locked();
  }

  void send_command_locked()
  {
    if (!connected_.load() || !command_transport_) {
      RCLCPP_ERROR(get_logger(), "Cannot send gripper command while disconnected");
      return;
    }
    try {
      command_transport_->send_frame(
        yumi_rapid_protocol::encode_gripper_command(
          {static_cast<float>(left_command_), static_cast<float>(right_command_)}),
        io_timeout_);
    } catch (const std::exception & error) {
      connected_.store(false);
      RCLCPP_ERROR(get_logger(), "Failed to send gripper command: %s", error.what());
    }
  }

  void publish_state()
  {
    float left = 0.0F;
    float right = 0.0F;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!state_valid_) {
        return;
      }
      left = left_position_;
      right = right_position_;
    }
    sensor_msgs::msg::JointState message;
    message.header.stamp = now();
    message.header.frame_id = "yumi_base_link";
    message.name = {"gripper_l_joint", "gripper_r_joint"};
    message.position = {
      static_cast<double>(left) * position_scale_,
      static_cast<double>(right) * position_scale_};
    state_publisher_->publish(message);
  }

  std::string robot_ip_;
  std::uint16_t state_port_{13002};
  std::uint16_t command_port_{13000};
  std::chrono::milliseconds connect_timeout_{2000};
  std::chrono::milliseconds io_timeout_{1000};
  std::chrono::milliseconds publish_period_{100};
  double default_force_{5.0};
  double maximum_force_{20.0};
  double position_scale_{1e-3};

  std::unique_ptr<yumi_rapid_protocol::TcpTransport> state_transport_;
  std::unique_ptr<yumi_rapid_protocol::TcpTransport> command_transport_;
  std::thread state_thread_;
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> connected_{false};

  std::mutex state_mutex_;
  float left_position_{0.0F};
  float right_position_{0.0F};
  std::uint32_t last_sequence_{0};
  bool state_valid_{false};

  std::mutex command_mutex_;
  double left_command_{0.0};
  double right_command_{0.0};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_publisher_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr left_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr right_subscription_;
  rclcpp::Service<yumi_hw::srv::YumiGrasp>::SharedPtr grasp_service_;
  rclcpp::Service<yumi_hw::srv::YumiGrasp>::SharedPtr release_service_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace yumi_hw

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<yumi_hw::YumiGripperNode>();
    node->start();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("yumi_gripper"), "Startup failed: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
