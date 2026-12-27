#include "yumi_egm_hw/yumi_egm_system.hpp"
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "abb_libegm/egm.pb.h"
#include "pluginlib/class_list_macros.hpp"

namespace yumi_egm_hw
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
constexpr double kRadians = 3.14159265358979323846 / 180.0;
YumiEgmSystem::~YumiEgmSystem() {stop();}
CallbackReturn YumiEgmSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
  try {
    const auto & p = info_.hardware_parameters;
    in_addr address{};
    if (inet_pton(AF_INET, p.at("robot_ip").c_str(), &address) != 1) {throw std::runtime_error("robot_ip must be IPv4");}
    // This experimental build must never listen for a hardware controller.
    if (address.s_addr != htonl(INADDR_LOOPBACK)) {
      throw std::runtime_error("V1 is restricted to 127.0.0.1");
    }
    robot_address_ = address.s_addr;
    velocity_enabled_ = p.count("offline_velocity") && p.at("offline_velocity") == "true";
    auto integer = [&](const char * key, int fallback) {
      auto it = p.find(key);
      if (it == p.end()) {return fallback;}
      std::size_t used = 0;
      int value = std::stoi(it->second, &used);
      if (used != it->second.size() || value <= 0) {throw std::runtime_error(key);}
      return value;
    };
    for (int a = 0; a < 2; ++a) {
      const int port = integer(a == 0 ? "egm_left_port" : "egm_right_port", 6510 + a);
      if (port > 65535) {throw std::runtime_error("invalid UDP port");}
      ports_[a] = static_cast<unsigned short>(port);
    }
    if (ports_[0] == ports_[1]) {throw std::runtime_error("EGM ports must differ");}
    feedback_timeout_ms_ = integer("feedback_timeout_ms", 100);
    command_timeout_ms_ = integer("command_timeout_ms", 100);
    activation_timeout_ms_ = integer("activation_timeout_ms", 30000);
    if (p.count("max_speed_deg_s")) {max_speed_ = std::stod(p.at("max_speed_deg_s"));}
    if (!std::isfinite(max_speed_) || max_speed_ <= 0.0) {throw std::runtime_error("invalid max_speed_deg_s");}
    if (info_.joints.size() != 14) {throw std::runtime_error("expected 14 joints");}
    for (int i = 0; i < 14; ++i) {
      names_[i] = "yumi_joint_" + std::to_string(i % 7 + 1) + (i < 7 ? "_l" : "_r");
      const auto joint = std::find_if(info_.joints.begin(), info_.joints.end(), [&](const auto & j) {return j.name == names_[i];});
      if (joint == info_.joints.end() || joint->command_interfaces.size() != (velocity_enabled_ ? 2u : 1u) ||
        (velocity_enabled_ && joint->command_interfaces[1].name != "velocity") ||
        joint->command_interfaces[0].name != "position" || joint->state_interfaces.size() != 2 ||
        std::none_of(joint->state_interfaces.begin(), joint->state_interfaces.end(), [](const auto & s) {return s.name == "position";}) ||
        std::none_of(joint->state_interfaces.begin(), joint->state_interfaces.end(), [](const auto & s) {return s.name == "velocity";}))
      {throw std::runtime_error("Unexpected EGM interfaces for selected mode");}
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Invalid EGM configuration: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}
CallbackReturn YumiEgmSystem::on_configure(const rclcpp_lifecycle::State &)
{
  stop();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    arms_ = {}; active_ = false; motion_ = false; faulted_ = false;
    claimed_.clear(); prepared_.clear();
    velocity_mode_ = false; requested_.fill(0); applied_.fill(0);
  }
  for (int a = 0; a < 2; ++a) {
    arms_[a].fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET; addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); addr.sin_port = htons(ports_[a]);
    if (arms_[a].fd < 0 || bind(arms_[a].fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      RCLCPP_ERROR(get_logger(), "Cannot bind EGM UDP port %u", ports_[a]); stop(); return CallbackReturn::ERROR;
    }
  }
  stop_ = false;
  worker_ = std::thread(&YumiEgmSystem::loop, this);
  return CallbackReturn::SUCCESS;
}
bool YumiEgmSystem::fresh() const
{
  const auto now = Clock::now();
  return std::all_of(arms_.begin(), arms_.end(), [&](const auto & a) {
    return a.valid && a.running && now - a.received < std::chrono::milliseconds(feedback_timeout_ms_);
  });
}
CallbackReturn YumiEgmSystem::on_activate(const rclcpp_lifecycle::State &)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!condition_.wait_for(lock, std::chrono::milliseconds(activation_timeout_ms_), [&] {return faulted_ || fresh();}) || faulted_) {
    RCLCPP_ERROR(get_logger(), "Activation requires fresh RUNNING EGM feedback from BOTH arms");
    return CallbackReturn::ERROR;
  }
  command_ = position_; sent_ = position_; active_ = true; command_time_ = Clock::now();
  for (int i = 0; i < 14; ++i) {
    set_state(names_[i] + "/position", position_[i]); set_state(names_[i] + "/velocity", velocity_[i]);
    set_command(names_[i] + "/position", position_[i]);
    if (velocity_enabled_) {set_command(names_[i] + "/velocity", 0.0);}
  }
  return CallbackReturn::SUCCESS;
}
CallbackReturn YumiEgmSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  velocity_mode_ = false; requested_.fill(0); applied_.fill(0);
  active_ = false; motion_ = false; claimed_.clear(); prepared_.clear(); command_ = position_;
  return CallbackReturn::SUCCESS;
}
void YumiEgmSystem::stop()
{
  stop_ = true;
  if (worker_.joinable()) {worker_.join();}
  for (auto & a : arms_) {if (a.fd >= 0) {close(a.fd); a.fd = -1;}}
}
CallbackReturn YumiEgmSystem::on_cleanup(const rclcpp_lifecycle::State &) {stop(); return CallbackReturn::SUCCESS;}
CallbackReturn YumiEgmSystem::on_shutdown(const rclcpp_lifecycle::State &) {stop(); return CallbackReturn::SUCCESS;}
CallbackReturn YumiEgmSystem::on_error(const rclcpp_lifecycle::State &) {stop(); return CallbackReturn::SUCCESS;}
void YumiEgmSystem::fault(const char * reason)
{
  if (!faulted_) {RCLCPP_ERROR(get_logger(), "EGM fault: %s. Both UDP replies inhibited; reset session to recover.", reason);}
  faulted_ = true; motion_ = false; condition_.notify_all();
}
return_type YumiEgmSystem::prepare_command_mode_switch(const std::vector<std::string> & start, const std::vector<std::string> & stop)
{
  std::lock_guard<std::mutex> lock(mutex_);
  prepared_ = claimed_;
  auto next = claimed_;
  for (const auto & s : stop) {next.erase(s);}
  for (const auto & s : start) {
    const auto slash = s.find('/');
    if (std::find(names_.begin(), names_.end(), s.substr(0, slash)) == names_.end()) {continue;}
    if (slash == std::string::npos || faulted_ || !fresh()) {return return_type::ERROR;}
    const auto kind = s.substr(slash);
    if (kind != "/position" && !(velocity_enabled_ && kind == "/velocity")) {
      return return_type::ERROR;
    }
    next.insert(s);
  }
  // One command family at a time, across both arms.
  if (!next.empty()) {
    const auto kind = next.begin()->substr(next.begin()->find('/'));
    for (const auto & key : next) {
      if (key.substr(key.find('/')) != kind) {return return_type::ERROR;}
    }
  }
  prepared_ = std::move(next);
  return return_type::OK;
}
return_type YumiEgmSystem::perform_command_mode_switch(const std::vector<std::string> &, const std::vector<std::string> &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (faulted_) {return return_type::ERROR;}
  claimed_ = prepared_; motion_ = !claimed_.empty(); command_ = position_; sent_ = position_; command_time_ = Clock::now();
  velocity_mode_ = motion_ && claimed_.begin()->find("/velocity") != std::string::npos;
  requested_.fill(0); applied_.fill(0);
  for (int i = 0; i < 14; ++i) {
    set_command(names_[i] + "/position", position_[i]);
    if (velocity_enabled_) {set_command(names_[i] + "/velocity", 0.0);}
  }
  return return_type::OK;
}
return_type YumiEgmSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (faulted_ || (active_ && !fresh())) {return return_type::ERROR;}
  for (int i = 0; i < 14; ++i) {
    if (arms_[i / 7].valid) {
      set_state(names_[i] + "/position", position_[i]); set_state(names_[i] + "/velocity", velocity_[i]);
    }
  }
  return return_type::OK;
}
return_type YumiEgmSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (faulted_) {return return_type::ERROR;}
  if (!active_) {return return_type::OK;}
  for (int i = 0; i < 14; ++i) {
    if (velocity_mode_) {
      const auto key = names_[i] + "/velocity";
      const double value = claimed_.count(key) ? get_command(key) : 0.0;
      if (!std::isfinite(value)) {fault("nonfinite velocity"); return return_type::ERROR;}
      requested_[i] = value;
      continue;
    }
    double value = claimed_.count(names_[i] + "/position") ? get_command(names_[i] + "/position") : position_[i];
    if (!std::isfinite(value)) {fault("nonfinite command"); return return_type::ERROR;}
    auto limit = info_.limits.find(names_[i]);
    if (limit != info_.limits.end() && limit->second.has_position_limits &&
      (value < limit->second.min_position || value > limit->second.max_position))
    {fault("command outside URDF joint limits"); return return_type::ERROR;}
    command_[i] = value;
  }
  command_time_ = Clock::now();
  return return_type::OK;
}
void YumiEgmSystem::loop()
{
  std::array<pollfd, 2> fds{{{arms_[0].fd, POLLIN, 0}, {arms_[1].fd, POLLIN, 0}}};
  while (!stop_) {
    const int result = poll(fds.data(), fds.size(), 5);
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    if (active_ && !fresh()) {fault("feedback timeout or robot not running");}
    if (active_ && motion_ && now - command_time_ > std::chrono::milliseconds(command_timeout_ms_)) {fault("controller write timeout");}
    if (result < 0) {fault("UDP poll failure");}
    if (faulted_) {continue;}
    for (int a = 0; a < 2; ++a) {
      if (!(fds[a].revents & POLLIN)) {continue;}
      char buffer[8192]; sockaddr_in peer{}; socklen_t length = sizeof(peer);
      const auto bytes = recvfrom(arms_[a].fd, buffer, sizeof(buffer), 0, reinterpret_cast<sockaddr *>(&peer), &length);
      if (bytes <= 0 || peer.sin_addr.s_addr != robot_address_) {continue;}
      abb::egm::EgmRobot input;
      if (!input.ParseFromArray(buffer, static_cast<int>(bytes)) || !input.has_header() || !input.header().has_seqno() ||
        !input.has_feedback() || input.feedback().joints().joints_size() != 6 ||
        input.feedback().externaljoints().joints_size() < 1) {continue;}
      auto & arm = arms_[a];
      const auto seq = input.header().seqno();
      if (arm.valid && static_cast<std::int32_t>(seq - arm.sequence) <= 0) {
        if (seq == 0 && arm.sequence != 0 && active_) {fault("robot EGM session restarted");}
        continue;
      }
      std::array<double, 7> wire{};
      for (int j = 0; j < 6; ++j) {wire[j] = input.feedback().joints().joints(j);}
      wire[6] = input.feedback().externaljoints().joints(0);
      if (!std::all_of(wire.begin(), wire.end(), [](double v) {return std::isfinite(v);})) {continue;}
      double dt = arm.valid ? std::chrono::duration<double>(now - arm.received).count() : 0.0;
      // names_ is numeric per arm. This code reads raw protobuf, before any Seven reordering.
      for (int j = 0; j < 7; ++j) {
        const int i = a * 7 + j;
        const double value = wire[kWireIndex[j]] * kRadians;
        velocity_[i] = dt > 0.0 ? (value - position_[i]) / dt : 0.0;
        position_[i] = value;
        if (!arm.valid || !active_ || !motion_) {sent_[i] = value;}
      }
      arm.valid = true; arm.sequence = seq; arm.received = now;
      arm.running = input.motorstate().state() == abb::egm::EgmMotorState::MOTORS_ON &&
        input.mcistate().state() == abb::egm::EgmMCIState::MCI_RUNNING &&
        input.rapidexecstate().state() == abb::egm::EgmRapidCtrlExecState::RAPID_RUNNING;
      if (active_ && !arm.running) {fault("robot left EGM RUNNING state"); break;}
      condition_.notify_all();
      if (active_ && motion_ && fresh()) {
        for (int j = 0; j < 7; ++j) {
          const int i = a * 7 + j;
          double speed = max_speed_ * kRadians;
          auto limit = info_.limits.find(names_[i]);
          if (limit != info_.limits.end() && limit->second.has_velocity_limits) {speed = std::min(speed, limit->second.max_velocity);}
          const double h = std::clamp(dt, 0.0, 0.02);
          if (velocity_mode_) {
            // Advance once per accepted feedback frame, not once per ROS write.
            const double desired = std::clamp(requested_[i], -speed, speed);
            const double dv = kAccelerationDegS2 * kRadians * h;
            const double previous = applied_[i];
            applied_[i] += std::clamp(desired - previous, -dv, dv);
            const double next = sent_[i] + 0.5 * (previous + applied_[i]) * h;
            if (!std::isfinite(next) || (limit != info_.limits.end() &&
              limit->second.has_position_limits &&
              (next < limit->second.min_position || next > limit->second.max_position)))
            {
              fault("integrated reference outside joint limits");
              break;
            }
            sent_[i] = next;
          } else {
            const double step = speed * h;
            sent_[i] += std::clamp(command_[i] - sent_[i], -step, step);
          }
        }
      }
      if (faulted_) {break;}
      for (int j = 0; j < 7; ++j) {wire[kWireIndex[j]] = sent_[a * 7 + j] / kRadians;}
      abb::egm::EgmSensor output;
      output.mutable_header()->set_seqno(arm.tx_sequence++);
      output.mutable_header()->set_mtype(abb::egm::EgmHeader::MSGTYPE_CORRECTION);
      for (int j = 0; j < 6; ++j) {output.mutable_planned()->mutable_joints()->add_joints(wire[j]);}
      output.mutable_planned()->mutable_externaljoints()->add_joints(wire[6]);
      if (velocity_mode_) {
        auto * ref = output.mutable_speedref();
        for (int j = 0; j < 7; ++j) {wire[kWireIndex[j]] = applied_[a * 7 + j] / kRadians;}
        for (int j = 0; j < 6; ++j) {ref->mutable_joints()->add_joints(wire[j]);}
        ref->mutable_externaljoints()->add_joints(wire[6]);
      }
      std::string encoded;
      if (!output.SerializeToString(&encoded) || sendto(arm.fd, encoded.data(), encoded.size(), 0, reinterpret_cast<sockaddr *>(&peer), length) < 0) {fault("UDP send failure"); break;}
    }
  }
}
}
PLUGINLIB_EXPORT_CLASS(yumi_egm_hw::YumiEgmSystem, hardware_interface::SystemInterface)
