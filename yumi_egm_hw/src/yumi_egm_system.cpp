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
    const auto ipv4 = [](const std::string & text) {
      in_addr address{};
      if (inet_pton(AF_INET, text.c_str(), &address) != 1 ||
        (ntohl(address.s_addr) >> 24) == 0 || (ntohl(address.s_addr) >> 24) >= 224)
      {throw std::runtime_error("expected unicast IPv4 address");}
      return address.s_addr;
    };
    robot_address_ = ipv4(p.at("robot_ip"));
    local_address_ = ipv4(p.count("egm_local_ip") ? p.at("egm_local_ip") : "127.0.0.1");
    const auto loopback = [](uint32_t ip) {return (ntohl(ip) >> 24) == 127;};
    if (loopback(robot_address_) != loopback(local_address_) ||
      (!loopback(local_address_) && local_address_ == robot_address_))
    {throw std::runtime_error("EGM requires matching local and peer networks");}
    const auto mode = p.count("egm_velocity") ? p.at("egm_velocity") : "false";
    if (mode != "true" && mode != "false") {throw std::runtime_error("invalid egm_velocity");}
    velocity_enabled_ = mode == "true";
    auto positive = [&](const char * key, double fallback) {
      auto it = p.find(key);
      if (it == p.end()) {return fallback;}
      std::size_t used = 0;
      double value = std::stod(it->second, &used);
      if (used != it->second.size() || !std::isfinite(value) || value <= 0) {
        throw std::runtime_error(key);
      }
      return value;
    };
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
    feedback_timeout_ms_ = integer("feedback_timeout_ms", velocity_enabled_ ? 35 : 100);
    command_timeout_ms_ = integer("command_timeout_ms", velocity_enabled_ ? 40 : 100);
    activation_timeout_ms_ = integer("activation_timeout_ms", 30000);
    max_speed_ = positive("max_speed_deg_s", velocity_enabled_ ? 3.2 : 10.0);
    acceleration_ = positive("max_acceleration_deg_s2", acceleration_);
    brake_error_ = positive("brake_error_deg", brake_error_);
    fault_error_ = positive("fault_error_deg", fault_error_);
    handover_range_ = positive("handover_range_deg", handover_range_);
    handover_error_ = positive("handover_error_deg", handover_error_);
    handover_ms_ = integer("handover_ms", handover_ms_);
    feedback_gap_ms_ = integer("feedback_gap_ms", feedback_gap_ms_);
    if (brake_error_ >= fault_error_) {throw std::runtime_error("invalid following error levels");}
    if (info_.joints.size() != 14) {throw std::runtime_error("expected 14 joints");}
    for (int i = 0; i < 14; ++i) {
      names_[i] = "yumi_joint_" + std::to_string(i % 7 + 1) + (i < 7 ? "_l" : "_r");
      const auto bounds = info_.limits.find(names_[i]);
      if (bounds == info_.limits.end()) {throw std::runtime_error("missing limits: " + names_[i]);}
      const auto & b = bounds->second;
      if (!b.has_position_limits || !b.has_velocity_limits || !std::isfinite(b.min_position) ||
        !std::isfinite(b.max_position) || b.min_position >= b.max_position ||
        !std::isfinite(b.max_velocity) || b.max_velocity <= 0)
      {throw std::runtime_error("invalid limits: " + names_[i]);}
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
    arms_ = {}; active_ = false; motion_ = false; faulted_ = false; braking_ = false;
    claimed_.clear(); prepared_.clear();
    velocity_mode_ = false; requested_.fill(0); applied_.fill(0);
  }
  for (int a = 0; a < 2; ++a) {
    arms_[a].fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET; addr.sin_addr.s_addr = local_address_; addr.sin_port = htons(ports_[a]);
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
bool YumiEgmSystem::ready_for_velocity() const
{
  for (const auto & arm : arms_) {
    if (arm.quiet_since == Clock::time_point{} ||
      arm.received - arm.quiet_since < std::chrono::milliseconds(handover_ms_)) {return false;}
  }
  for (size_t i = 0; i < sent_.size(); ++i) {
    if (std::abs(position_[i] - arms_[i / 7].quiet_origin[i % 7]) >= handover_error_ * kRadians ||
      applied_[i] != 0.0 || requested_[i] != 0.0) {return false;}
  }
  return true;
}
void YumiEgmSystem::brake(const char * reason)
{
  if (!braking_) {RCLCPP_ERROR(get_logger(), "EGM braking: %s. Reset session to recover.", reason);}
  braking_ = true;
  requested_.fill(0.0);
}
CallbackReturn YumiEgmSystem::on_activate(const rclcpp_lifecycle::State &)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!condition_.wait_for(lock, std::chrono::milliseconds(activation_timeout_ms_), [&] {return faulted_ || fresh();}) || faulted_) {
    RCLCPP_ERROR(get_logger(), "Activation requires fresh RUNNING EGM feedback from BOTH arms");
    return CallbackReturn::ERROR;
  }
  if (braking_) {return CallbackReturn::ERROR;}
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
  if (!next.empty() && next != claimed_ && (velocity_mode_ || braking_ || !active_ ||
    (next.begin()->find("/velocity") != std::string::npos && !ready_for_velocity())))
  {return return_type::ERROR;}
  prepared_ = std::move(next);
  return return_type::OK;
}
return_type YumiEgmSystem::perform_command_mode_switch(const std::vector<std::string> &, const std::vector<std::string> &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (faulted_) {return return_type::ERROR;}
  if (prepared_ == claimed_) {return return_type::OK;}
  // Velocity ownership changes go through a full release and a fresh handover.
  if (velocity_mode_ && !prepared_.empty()) {return return_type::ERROR;}
  if (!prepared_.empty() && (!active_ || !fresh() || braking_ ||
    (prepared_.begin()->find("/velocity") != std::string::npos && !ready_for_velocity())))
  {return return_type::ERROR;}
  for (auto & arm : arms_) {arm.quiet_since = {};}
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
  // ERROR tears down the ROS hardware immediately. While braking, discard
  // writes and let the feedback thread send the ramp through its zero sample.
  const auto brake_status = [this]() {
    return std::all_of(applied_.begin(), applied_.end(), [](double v) {return v == 0.;}) ?
      return_type::DEACTIVATE : return_type::OK;
  };
  if (motion_ && Clock::now() - command_time_ > std::chrono::milliseconds(command_timeout_ms_)) {
    if (!velocity_mode_) {fault("controller write timeout"); return return_type::ERROR;}
    brake("stale velocity write");
  }
  if (braking_) {return brake_status();}
  for (int i = 0; i < 14; ++i) {
    if (velocity_mode_) {
      const auto key = names_[i] + "/velocity";
      const double value = claimed_.count(key) ? get_command(key) : 0.0;
      if (!std::isfinite(value)) {fault("nonfinite velocity"); return return_type::ERROR;}
      if (std::abs(value) > max_speed_ * kRadians) {
        brake("velocity command exceeds configured limit");
        return brake_status();
      }
      requested_[i] = value;
      continue;
    }
    double value = claimed_.count(names_[i] + "/position") ? get_command(names_[i] + "/position") : position_[i];
    if (!std::isfinite(value)) {fault("nonfinite command"); return return_type::ERROR;}
    const auto & limit = info_.limits.at(names_[i]);
    if (value < limit.min_position || value > limit.max_position)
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
    if (active_ && motion_ && now - command_time_ > std::chrono::milliseconds(command_timeout_ms_)) {
      if (velocity_mode_) {brake("velocity command timeout");}
      else {fault("controller write timeout");}
    }
    if (result < 0) {fault("UDP poll failure");}
    if (faulted_) {return;}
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
      if (arm.valid && peer.sin_port != arm.peer_port) {fault("EGM peer port changed"); break;}
      arm.peer_port = peer.sin_port;
      const auto seq = input.header().seqno();
      if (arm.valid && static_cast<std::int32_t>(seq - arm.sequence) <= 0) {
        if (seq == 0 && arm.sequence != 0 && active_) {fault("robot EGM session restarted"); break;}
        continue;
      }
      const bool gap = arm.valid && seq - arm.sequence != 1;
      std::array<double, 7> wire{};
      for (int j = 0; j < 6; ++j) {wire[j] = input.feedback().joints().joints(j);}
      wire[6] = input.feedback().externaljoints().joints(0);
      if (!std::all_of(wire.begin(), wire.end(), [](double v) {return std::isfinite(v);})) {fault("invalid feedback"); break;}
      double dt = arm.valid ? std::chrono::duration<double>(now - arm.received).count() : 0.0;
      const bool late = dt > feedback_gap_ms_ * 0.001;
      if (velocity_mode_ && (gap || late)) {
        if (!braking_) {
          RCLCPP_ERROR(get_logger(), "EGM arm=%d seq=%u previous=%u gap_ms=%.3f",
            a, seq, arm.sequence, dt * 1000.);
        }
        brake("velocity feedback gap");
      }
      bool restart_window = gap || late || arm.quiet_since == Clock::time_point{};
      // names_ is numeric per arm. This code reads raw protobuf, before any Seven reordering.
      for (int j = 0; j < 7; ++j) {
        const int i = a * 7 + j;
        const double value = wire[kWireIndex[j]] * kRadians;
        velocity_[i] = dt > 0.0 ? (value - position_[i]) / dt : 0.0;
        position_[i] = value;
        const auto & bounds = info_.limits.at(names_[i]);
        if (value < bounds.min_position || value > bounds.max_position) {
          fault("feedback outside joint limits"); break;
        }
        if (velocity_mode_) {
          const double error = std::abs(value - sent_[i]) / kRadians;
          if (error > fault_error_) {fault("velocity following error"); break;}
          if (error > brake_error_) {brake("velocity following error");}
        }
        if (!arm.valid || !active_ || !motion_) {sent_[i] = value;}
        if (velocity_enabled_ && !motion_) {
          arm.low[j] = std::min(arm.low[j], value);
          arm.high[j] = std::max(arm.high[j], value);
          if (arm.high[j] - arm.low[j] >= handover_range_ * kRadians) {restart_window = true;}
        }
      }
      if (faulted_) {break;}
      // Observe quiet feedback while unclaimed, independent of any task start pose.
      if (velocity_enabled_ && !motion_ && restart_window) {
        arm.quiet_since = now;
        std::copy_n(position_.begin() + a * 7, 7, arm.low.begin());
        arm.high = arm.low;
        arm.quiet_origin = arm.low;
      }
      arm.valid = true; arm.sequence = seq; arm.received = now;
      arm.running = input.motorstate().state() == abb::egm::EgmMotorState::MOTORS_ON &&
        input.mcistate().state() == abb::egm::EgmMCIState::MCI_RUNNING &&
        input.rapidexecstate().state() == abb::egm::EgmRapidCtrlExecState::RAPID_RUNNING;
      if (!arm.running) {arm.quiet_since = {};}
      if (active_ && !arm.running) {fault("robot left EGM RUNNING state"); break;}
      condition_.notify_all();
      if (active_ && motion_ && fresh()) {
        const double h = std::clamp(dt, 0.0, 0.02);
        const double dv = acceleration_ * kRadians * h;
        double scale = 0.0;
        if (braking_) {
          double peak = 0.0;
          for (int j = 0; j < 7; ++j) {peak = std::max(peak, std::abs(applied_[a * 7 + j]));}
          if (peak > 0.0) {scale = std::max(0.0, 1.0 - dv / peak);}
        }
        for (int j = 0; j < 7; ++j) {
          const int i = a * 7 + j;
          const auto & limit = info_.limits.at(names_[i]);
          const double speed = std::min(max_speed_ * kRadians, limit.max_velocity);
          if (velocity_mode_) {
            // Advance once per accepted feedback frame, not once per ROS write.
            const double desired = braking_ ? applied_[i] * scale :
              std::clamp(requested_[i], -speed, speed);
            const double previous = applied_[i];
            applied_[i] += std::clamp(desired - previous, -dv, dv);
            const double next = sent_[i] + 0.5 * (previous + applied_[i]) * h;
            if (!std::isfinite(next) || next < limit.min_position || next > limit.max_position)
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
