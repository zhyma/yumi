#include "guard.hpp"

#include <atomic>
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yumi_velocity_controller/msg/dual_arm_velocity.hpp>

namespace yumi_velocity_controller
{
using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;
using Trigger = std_srvs::srv::Trigger;
using Status = std_msgs::msg::String;

namespace
{
Nanoseconds monotonic_now()
{
  using namespace std::chrono;
  return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

InterfaceConfiguration interfaces(const std::string & suffix)
{
  InterfaceConfiguration config{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const std::string arm : {"l", "r"}) {
    for (int j : {1, 2, 7, 3, 4, 5, 6}) {
      config.names.push_back("yumi_joint_" + std::to_string(j) + "_" + arm + suffix);
    }
  }
  return config;
}

struct Snapshot
{
  State state;
  Reason reason;
};
}  // namespace

class YumiVelocityController final : public controller_interface::ControllerInterface
{
public:
  CallbackReturn on_init() override
  {
    auto_declare<int>("command_timeout_ms", 100);
    auto_declare<double>("startup_range_deg", startup_range_deg);
    auto_declare<double>("max_velocity_deg_s", 1.0);
    return CallbackReturn::SUCCESS;
  }

  InterfaceConfiguration command_interface_configuration() const override
  {
    return interfaces("/velocity");
  }

  InterfaceConfiguration state_interface_configuration() const override
  {
    return interfaces("/position");
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    const auto node = get_node();
    const auto timeout = node->get_parameter("command_timeout_ms").as_int();
    const double limit = node->get_parameter("max_velocity_deg_s").as_double();
    if (timeout <= 0 || timeout > 100 || !std::isfinite(limit) || limit <= 0 || limit > 10.) {
      RCLCPP_ERROR(node->get_logger(), "Require 0 < timeout <= 100 ms and 0 < limit <= 10 deg/s");
      return CallbackReturn::ERROR;
    }
    const auto range = node->get_parameter("startup_range_deg").as_double();
    if (!(range == 0.03 || range == startup_range_deg)) {return CallbackReturn::ERROR;}
    const auto previous = guard_.reason();
    guard_ = Guard(timeout * ms, limit * rad, range * rad);
    if (previous != Reason::None) {guard_.halt(previous);}
    subscription_ = node->create_subscription<msg::DualArmVelocity>(
      "~/commands", rclcpp::QoS(1),
      [this](const msg::DualArmVelocity & m) {
        samples_.writeFromNonRT({m.monotonic_ns, monotonic_now(), m.sequence, m.velocity});
      });
    enable_ = service("~/enable", Request::Enable);
    stop_ = service("~/stop", Request::Stop);
    reset_ = service("~/reset", Request::Reset);
    status_ = node->create_publisher<Status>("~/status", 1);
    timer_ = node->create_wall_timer(std::chrono::milliseconds(20), [this]() {
      static constexpr const char * states[] = {
        "INACTIVE", "SETTLING", "DISABLED", "READY", "RUNNING", "STOPPING", "BRAKING", "FAULT"};
      static constexpr const char * reasons[] = {
        "NONE", "TIMEOUT", "INVALID_VELOCITY", "INVALID_FEEDBACK", "WRITE_FAILURE"};
      const auto snapshot = snapshot_.load();
      Status message;
      message.data = states[static_cast<int>(snapshot.state)];
      if (snapshot.reason != Reason::None) {
        message.data += " ";
        message.data += reasons[static_cast<int>(snapshot.reason)];
      }
      status_->publish(message);
    });
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    const auto commands = command_interface_configuration().names;
    const auto states = state_interface_configuration().names;
    if (command_interfaces_.size() != commands.size() || state_interfaces_.size() != states.size()) {
      return CallbackReturn::ERROR;
    }
    for (size_t i = 0; i < commands.size(); ++i) {
      if (command_interfaces_[i].get_name() != commands[i] ||
        state_interfaces_[i].get_name() != states[i])
      {
        return CallbackReturn::ERROR;
      }
    }
    request_.store(Request::None);
    guard_.activate();
    if (!write_all(Joints{})) {return CallbackReturn::ERROR;}
    snapshot_.store({guard_.state(), guard_.reason()});
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    snapshot_.store({State::Inactive, guard_.reason()});
    request_.store(Request::None);
    return write_all(Joints{}) ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }

  return_type update(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    Joints position;
    for (size_t i = 0; i < position.size(); ++i) {
      position[i] = state_interfaces_[i].get_optional().value_or(
        std::numeric_limits<double>::quiet_NaN());
    }
    const auto action = request_.exchange(Request::None);
    const auto & sample = *samples_.readFromRT();
    guard_.tick(monotonic_now(), position, sample, action);
    // Keep the interfaces claimed throughout a watchdog stop. The EGM driver
    // ramps the actual commands down while we continue writing all 14 zeros.
    if (!write_all(guard_.output())) {
      guard_.halt(Reason::WriteFailure);
      write_all(Joints{});
      snapshot_.store({State::Inactive, guard_.reason()});
      return return_type::ERROR;
    }
    snapshot_.store({guard_.state(), guard_.reason()});
    return return_type::OK;
  }

private:
  bool write_all(const Joints & values)
  {
    bool success = true;
    for (size_t i = 0; i < values.size(); ++i) {
      success &= command_interfaces_[i].set_value(values[i]);
    }
    return success;
  }

  rclcpp::Service<Trigger>::SharedPtr service(const char * topic, Request action)
  {
    return get_node()->create_service<Trigger>(
      topic, [this, action](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {
        const auto state = snapshot_.load().state;
        Request empty = Request::None;
        if (action == Request::Stop && state != State::Inactive) {
          request_.store(action);  // Stop overrides pending enable or reset.
          reply->success = true;
        } else if ((action == Request::Enable && state == State::Disabled) ||
          (action == Request::Reset && state == State::Fault))
        {
          reply->success = request_.compare_exchange_strong(empty, action);
        }
        reply->message = reply->success ? "Queued; confirm via status" : "Wrong state or busy";
      });
  }

  Guard guard_;
  realtime_tools::RealtimeBuffer<Sample> samples_;
  std::atomic<Request> request_{Request::None};
  std::atomic<Snapshot> snapshot_{Snapshot{State::Inactive, Reason::None}};
  rclcpp::Subscription<msg::DualArmVelocity>::SharedPtr subscription_;
  rclcpp::Service<Trigger>::SharedPtr enable_, stop_, reset_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace yumi_velocity_controller

PLUGINLIB_EXPORT_CLASS(
  yumi_velocity_controller::YumiVelocityController, controller_interface::ControllerInterface)
