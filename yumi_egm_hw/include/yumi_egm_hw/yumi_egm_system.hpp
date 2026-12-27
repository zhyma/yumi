#ifndef YUMI_EGM_HW__YUMI_EGM_SYSTEM_HPP_
#define YUMI_EGM_HW__YUMI_EGM_SYSTEM_HPP_
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <set>
#include <thread>
#include "hardware_interface/system_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace yumi_egm_hw
{
// Shared software limit for position references and velocity feedforward.
inline constexpr double kDefaultMaxSpeedDegS = 10.0;

// Indexed by the numeric suffix of names_ minus one, for both feedback and commands.
// Raw protobuf slots are joints[0..5] = J1..J6, externalJoints[0] = J7.
// The controller resolves its chain order (1,2,7,3,4,5,6) by name.
constexpr std::array<int, 7> kWireIndex{0, 1, 2, 3, 4, 5, 6};
class YumiEgmSystem : public hardware_interface::SystemInterface
{
public:
  ~YumiEgmSystem() override;
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams &) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  hardware_interface::return_type prepare_command_mode_switch(const std::vector<std::string> &, const std::vector<std::string> &) override;
  hardware_interface::return_type perform_command_mode_switch(const std::vector<std::string> &, const std::vector<std::string> &) override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;
private:
  using Clock = std::chrono::steady_clock;
  struct Arm {
    int fd{-1};
    uint16_t peer_port{};
    Clock::time_point quiet_since{};
    std::array<double, 7> low{}, high{}, quiet_origin{};
    bool valid{false};
    bool running{false};
    std::uint32_t sequence{0}, tx_sequence{0};
    Clock::time_point received{};
  };
  void loop();
  void stop();
  void fault(const char *);
  bool fresh() const;
  bool ready_for_velocity() const;
  void brake(const char * reason);
  std::array<Arm, 2> arms_;
  std::array<std::string, 14> names_;
  std::array<double, 14> position_{}, velocity_{}, command_{}, sent_{};
  std::array<unsigned short, 2> ports_{6510, 6511};
  std::uint32_t robot_address_{}, local_address_{};
  int feedback_timeout_ms_{100}, command_timeout_ms_{100}, activation_timeout_ms_{30000};
  // Velocity commands are in rad/s. The wire uses degrees/s.
  bool velocity_enabled_{false}, velocity_mode_{false};
  std::array<double, 14> requested_{}, applied_{};
  bool braking_{false};
  double acceleration_{10.0};  // degrees/s^2
  double brake_error_{0.28}, fault_error_{0.45};  // degrees
  double handover_range_{0.03}, handover_error_{0.05};  // degrees
  int handover_ms_{300}, feedback_gap_ms_{20};
  double max_speed_{kDefaultMaxSpeedDegS};  // degrees/s, further limited by URDF
  std::atomic<bool> stop_{false};
  std::thread worker_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  bool active_{false}, motion_{false}, faulted_{false};
  Clock::time_point command_time_{};
  std::set<std::string> claimed_, prepared_;
};
}
#endif
