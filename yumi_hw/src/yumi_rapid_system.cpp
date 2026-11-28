#include "yumi_hw/yumi_rapid_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace yumi_hw
{
namespace
{

const std::array<const char *, yumi_rapid_protocol::kArmJointCount> kExpectedJoints = {
  "yumi_joint_1_l", "yumi_joint_2_l", "yumi_joint_3_l", "yumi_joint_4_l",
  "yumi_joint_5_l", "yumi_joint_6_l", "yumi_joint_7_l", "yumi_joint_1_r",
  "yumi_joint_2_r", "yumi_joint_3_r", "yumi_joint_4_r", "yumi_joint_5_r",
  "yumi_joint_6_r", "yumi_joint_7_r"};

bool has_interface(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces, const std::string & name)
{
  return std::any_of(
    interfaces.begin(), interfaces.end(),
    [&name](const auto & interface) {return interface.name == name;});
}

template<typename DurationT>
DurationT parse_duration(
  const std::unordered_map<std::string, std::string> & parameters,
  const std::string & name, DurationT fallback)
{
  const auto found = parameters.find(name);
  if (found == parameters.end()) {
    return fallback;
  }
  const long long milliseconds = std::stoll(found->second);
  if (milliseconds <= 0) {
    throw std::invalid_argument(name + " must be positive");
  }
  return DurationT(milliseconds);
}

}  // namespace

YumiRapidSystem::~YumiRapidSystem()
{
  stop_communication();
}

hardware_interface::CallbackReturn YumiRapidSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!validate_hardware_info()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  try {
    const auto & parameters = params.hardware_info.hardware_parameters;
    const auto ip = parameters.find("robot_ip");
    robot_ip_ = ip == parameters.end() ? "192.168.125.1" : ip->second;
    const auto port = parameters.find("arm_port");
    const unsigned long parsed_port =
      port == parameters.end() ? 11002UL : std::stoul(port->second);
    if (parsed_port == 0UL || parsed_port > 65535UL) {
      throw std::invalid_argument("arm_port must be in 1..65535");
    }
    arm_port_ = static_cast<std::uint16_t>(parsed_port);
    connect_timeout_ = parse_duration(parameters, "connect_timeout_ms", connect_timeout_);
    io_timeout_ = parse_duration(parameters, "io_timeout_ms", io_timeout_);
    activation_timeout_ = parse_duration(parameters, "activation_timeout_ms", activation_timeout_);
    state_timeout_ = parse_duration(parameters, "state_timeout_ms", state_timeout_);
    const auto alpha = parameters.find("velocity_filter_alpha");
    if (alpha != parameters.end()) {
      velocity_filter_alpha_ = std::stod(alpha->second);
    }
    if (!(velocity_filter_alpha_ > 0.0 && velocity_filter_alpha_ <= 1.0)) {
      throw std::invalid_argument("velocity_filter_alpha must be in (0, 1]");
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "Invalid YuMi hardware parameter: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool YumiRapidSystem::validate_hardware_info() const
{
  if (info_.joints.size() != kJointCount) {
    RCLCPP_ERROR(get_logger(), "Expected 14 joints, received %zu", info_.joints.size());
    return false;
  }
  for (std::size_t index = 0; index < kJointCount; ++index) {
    const auto & joint = info_.joints[index];
    if (joint.name != kExpectedJoints[index]) {
      RCLCPP_ERROR(
        get_logger(), "Protocol joint %zu must be '%s', received '%s'", index,
        kExpectedJoints[index], joint.name.c_str());
      return false;
    }
    if (!has_interface(joint.command_interfaces, hardware_interface::HW_IF_POSITION) ||
      !has_interface(joint.command_interfaces, hardware_interface::HW_IF_VELOCITY) ||
      !has_interface(joint.state_interfaces, hardware_interface::HW_IF_POSITION) ||
      !has_interface(joint.state_interfaces, hardware_interface::HW_IF_VELOCITY))
    {
      RCLCPP_ERROR(
        get_logger(), "Joint '%s' must expose position/velocity command and state interfaces",
        joint.name.c_str());
      return false;
    }
  }
  return true;
}

hardware_interface::CallbackReturn YumiRapidSystem::on_configure(
  const rclcpp_lifecycle::State &)
{
  stop_communication();
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    state_valid_ = false;
    state_generation_ = 0;
    applied_generation_ = 0;
    communication_error_.clear();
    filtered_velocity_.fill(0.0);
    protocol_mode_ = yumi_rapid_protocol::ArmMode::kPosition;
    active_command_interfaces_.clear();
    prepared_mode_.reset();
  }
  try {
    transport_ = std::make_unique<yumi_rapid_protocol::TcpTransport>();
    transport_->connect(robot_ip_, arm_port_, connect_timeout_);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(
      get_logger(), "Could not connect to YuMi arm server at %s:%u: %s",
      robot_ip_.c_str(), arm_port_, error.what());
    transport_.reset();
    return hardware_interface::CallbackReturn::ERROR;
  }
  stop_requested_.store(false);
  connected_.store(true);
  communication_thread_ = std::thread(&YumiRapidSystem::communication_loop, this);
  RCLCPP_INFO(
    get_logger(), "Connected to YuMi arm server at %s:%u", robot_ip_.c_str(), arm_port_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn YumiRapidSystem::on_activate(
  const rclcpp_lifecycle::State &)
{
  std::unique_lock<std::mutex> lock(data_mutex_);
  const bool ready = state_condition_.wait_for(
    lock, activation_timeout_, [this]() {return state_valid_ || !connected_.load();});
  if (!ready || !state_valid_ || !connected_.load()) {
    RCLCPP_ERROR(
      get_logger(), "YuMi activation failed before valid feedback: %s",
      communication_error_.empty() ? "timeout" : communication_error_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  protocol_command_ = latest_position_;
  protocol_mode_ = yumi_rapid_protocol::ArmMode::kPosition;
  const auto initial_position = latest_position_;
  lock.unlock();
  for (std::size_t index = 0; index < kJointCount; ++index) {
    set_command(interface_key(index, hardware_interface::HW_IF_POSITION), initial_position[index]);
    set_command(interface_key(index, hardware_interface::HW_IF_VELOCITY), 0.0);
  }
  active_.store(true);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn YumiRapidSystem::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  active_.store(false);
  std::lock_guard<std::mutex> lock(data_mutex_);
  protocol_command_ = latest_position_;
  protocol_mode_ = yumi_rapid_protocol::ArmMode::kPosition;
  active_command_interfaces_.clear();
  prepared_mode_.reset();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn YumiRapidSystem::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  stop_communication();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn YumiRapidSystem::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  stop_communication();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn YumiRapidSystem::on_error(
  const rclcpp_lifecycle::State &)
{
  stop_communication();
  return hardware_interface::CallbackReturn::SUCCESS;
}

void YumiRapidSystem::stop_communication() noexcept
{
  active_.store(false);
  stop_requested_.store(true);
  if (transport_) {
    transport_->close();
  }
  if (communication_thread_.joinable()) {
    communication_thread_.join();
  }
  connected_.store(false);
  transport_.reset();
  state_condition_.notify_all();
}

void YumiRapidSystem::communication_loop()
{
  try {
    while (!stop_requested_.load()) {
      const auto frame = transport_->receive_frame(io_timeout_);
      const auto state = yumi_rapid_protocol::decode_arm_state(frame);
      yumi_rapid_protocol::ArmCommand command;
      command.sequence = state.sequence;
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        for (std::size_t index = 0; index < kJointCount; ++index) {
          latest_position_[index] = static_cast<double>(state.slots[index]);
        }
        latest_state_time_ = std::chrono::steady_clock::now();
        ++state_generation_;
        if (!state_valid_) {
          protocol_command_ = latest_position_;
          state_valid_ = true;
        }
        for (std::size_t index = 0; index < kJointCount; ++index) {
          command.joints[index] = static_cast<float>(protocol_command_[index]);
        }
        command.mode = protocol_mode_;
      }
      state_condition_.notify_all();
      transport_->send_frame(yumi_rapid_protocol::encode_arm_command(command), io_timeout_);
    }
  } catch (const yumi_rapid_protocol::TimeoutError & error) {
    if (!stop_requested_.load()) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      communication_error_ = error.what();
    }
  } catch (const std::exception & error) {
    if (!stop_requested_.load()) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      communication_error_ = error.what();
    }
  }
  connected_.store(false);
  state_condition_.notify_all();
}

std::string YumiRapidSystem::interface_key(
  std::size_t joint, const char * interface_name) const
{
  return info_.joints[joint].name + "/" + interface_name;
}

bool YumiRapidSystem::is_our_interface(const std::string & key) const
{
  return std::any_of(
    info_.joints.begin(), info_.joints.end(), [&key](const auto & joint) {
      return key == joint.name + "/" + hardware_interface::HW_IF_POSITION ||
             key == joint.name + "/" + hardware_interface::HW_IF_VELOCITY;
    });
}

hardware_interface::return_type YumiRapidSystem::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  std::set<std::string> proposed = active_command_interfaces_;
  for (const auto & key : stop_interfaces) {
    if (is_our_interface(key)) {
      proposed.erase(key);
    }
  }
  for (const auto & key : start_interfaces) {
    if (is_our_interface(key)) {
      proposed.insert(key);
    }
  }
  bool position = false;
  bool velocity = false;
  for (const auto & key : proposed) {
    position = position || key.find("/position") != std::string::npos;
    velocity = velocity || key.find("/velocity") != std::string::npos;
  }
  if (position && velocity) {
    RCLCPP_ERROR(get_logger(), "YuMi has one global mode; position and velocity cannot be active together");
    prepared_mode_.reset();
    return hardware_interface::return_type::ERROR;
  }
  prepared_mode_ = velocity ? yumi_rapid_protocol::ArmMode::kVelocity :
    yumi_rapid_protocol::ArmMode::kPosition;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type YumiRapidSystem::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  std::array<double, kJointCount> initial_position;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!prepared_mode_.has_value()) {
      return hardware_interface::return_type::ERROR;
    }
    for (const auto & key : stop_interfaces) {
      if (is_our_interface(key)) {
        active_command_interfaces_.erase(key);
      }
    }
    for (const auto & key : start_interfaces) {
      if (is_our_interface(key)) {
        active_command_interfaces_.insert(key);
      }
    }
    initial_position = latest_position_;
    protocol_mode_ = *prepared_mode_;
    protocol_command_ = protocol_mode_ == yumi_rapid_protocol::ArmMode::kPosition ?
      initial_position : std::array<double, kJointCount>{};
    prepared_mode_.reset();
  }
  for (std::size_t index = 0; index < kJointCount; ++index) {
    set_command(interface_key(index, hardware_interface::HW_IF_POSITION), initial_position[index]);
    set_command(interface_key(index, hardware_interface::HW_IF_VELOCITY), 0.0);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type YumiRapidSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::array<double, kJointCount> position{};
  std::array<double, kJointCount> velocity{};
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!state_valid_ || !connected_.load()) {
      return hardware_interface::return_type::ERROR;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now - latest_state_time_ > state_timeout_) {
      return hardware_interface::return_type::ERROR;
    }
    if (state_generation_ != applied_generation_) {
      if (applied_generation_ != 0U) {
        const double dt = std::chrono::duration<double>(latest_state_time_ - applied_state_time_).count();
        if (dt > 1e-6 && std::isfinite(dt)) {
          for (std::size_t index = 0; index < kJointCount; ++index) {
            const double raw = (latest_position_[index] - previous_position_[index]) / dt;
            filtered_velocity_[index] = velocity_filter_alpha_ * raw +
              (1.0 - velocity_filter_alpha_) * filtered_velocity_[index];
          }
        }
      }
      previous_position_ = latest_position_;
      applied_state_time_ = latest_state_time_;
      applied_generation_ = state_generation_;
    }
    position = latest_position_;
    velocity = filtered_velocity_;
  }
  for (std::size_t index = 0; index < kJointCount; ++index) {
    set_state(interface_key(index, hardware_interface::HW_IF_POSITION), position[index]);
    set_state(interface_key(index, hardware_interface::HW_IF_VELOCITY), velocity[index]);
  }
  return hardware_interface::return_type::OK;
}

double YumiRapidSystem::clamp_command(
  std::size_t joint, double command, bool velocity) const
{
  const auto limits = info_.limits.find(info_.joints[joint].name);
  if (limits == info_.limits.end()) {
    return command;
  }
  if (velocity && limits->second.has_velocity_limits) {
    return std::clamp(command, -limits->second.max_velocity, limits->second.max_velocity);
  }
  if (!velocity && limits->second.has_position_limits) {
    return std::clamp(command, limits->second.min_position, limits->second.max_position);
  }
  return command;
}

hardware_interface::return_type YumiRapidSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_.load() || !connected_.load()) {
    return active_.load() ? hardware_interface::return_type::ERROR : hardware_interface::return_type::OK;
  }
  std::array<double, kJointCount> next{};
  yumi_rapid_protocol::ArmMode mode;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    mode = protocol_mode_;
    for (std::size_t index = 0; index < kJointCount; ++index) {
      const bool velocity = mode == yumi_rapid_protocol::ArmMode::kVelocity;
      const std::string key = interface_key(
        index, velocity ? hardware_interface::HW_IF_VELOCITY : hardware_interface::HW_IF_POSITION);
      if (active_command_interfaces_.count(key) == 0U) {
        // A measured hold position must never turn into a move towards a URDF limit.
        next[index] = velocity ? 0.0 : latest_position_[index];
        continue;
      }
      const double value = get_command<double>(key);
      if (!std::isfinite(value)) {
        RCLCPP_ERROR(get_logger(), "Rejecting non-finite command for %s", key.c_str());
        return hardware_interface::return_type::ERROR;
      }
      next[index] = clamp_command(index, value, velocity);
    }
    protocol_command_ = next;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace yumi_hw

PLUGINLIB_EXPORT_CLASS(yumi_hw::YumiRapidSystem, hardware_interface::SystemInterface)
