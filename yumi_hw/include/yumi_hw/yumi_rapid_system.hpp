#ifndef YUMI_HW__YUMI_RAPID_SYSTEM_HPP_
#define YUMI_HW__YUMI_RAPID_SYSTEM_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "yumi_rapid_protocol/codec.hpp"
#include "yumi_rapid_protocol/tcp_transport.hpp"

namespace yumi_hw
{

class YumiRapidSystem : public hardware_interface::SystemInterface
{
public:
  ~YumiRapidSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr std::size_t kJointCount = yumi_rapid_protocol::kArmJointCount;

  bool validate_hardware_info() const;
  void communication_loop();
  void stop_communication() noexcept;
  bool is_our_interface(const std::string & key) const;
  double clamp_command(std::size_t joint, double command, bool velocity) const;
  std::string interface_key(std::size_t joint, const char * interface_name) const;

  std::string robot_ip_;
  std::uint16_t arm_port_{11002};
  std::chrono::milliseconds connect_timeout_{2000};
  std::chrono::milliseconds io_timeout_{1000};
  std::chrono::milliseconds activation_timeout_{3000};
  std::chrono::milliseconds state_timeout_{1000};
  double velocity_filter_alpha_{0.04};

  std::unique_ptr<yumi_rapid_protocol::TcpTransport> transport_;
  std::thread communication_thread_;
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> connected_{false};
  std::atomic<bool> active_{false};

  mutable std::mutex data_mutex_;
  std::condition_variable state_condition_;
  std::array<double, kJointCount> latest_position_{};
  std::array<double, kJointCount> previous_position_{};
  std::array<double, kJointCount> filtered_velocity_{};
  std::array<double, kJointCount> protocol_command_{};
  yumi_rapid_protocol::ArmMode protocol_mode_{yumi_rapid_protocol::ArmMode::kPosition};
  std::chrono::steady_clock::time_point latest_state_time_{};
  std::chrono::steady_clock::time_point applied_state_time_{};
  std::uint64_t state_generation_{0};
  std::uint64_t applied_generation_{0};
  bool state_valid_{false};
  std::string communication_error_;

  std::set<std::string> active_command_interfaces_;
  std::optional<yumi_rapid_protocol::ArmMode> prepared_mode_;
};

}  // namespace yumi_hw

#endif  // YUMI_HW__YUMI_RAPID_SYSTEM_HPP_
