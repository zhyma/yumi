#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/logging.hpp"
#include "yumi_hw/yumi_rapid_system.hpp"
#include "yumi_rapid_protocol/codec.hpp"
#include "yumi_rapid_protocol/tcp_transport.hpp"

using namespace std::chrono_literals;

namespace
{

const std::vector<std::string> kJoints = {
  "yumi_joint_1_l", "yumi_joint_2_l", "yumi_joint_3_l", "yumi_joint_4_l",
  "yumi_joint_5_l", "yumi_joint_6_l", "yumi_joint_7_l", "yumi_joint_1_r",
  "yumi_joint_2_r", "yumi_joint_3_r", "yumi_joint_4_r", "yumi_joint_5_r",
  "yumi_joint_6_r", "yumi_joint_7_r"};

hardware_interface::HardwareComponentParams make_params(std::uint16_t port = 11002)
{
  hardware_interface::HardwareComponentParams params;
  params.logger = rclcpp::get_logger("test_yumi_rapid_system");
  params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  params.hardware_info.name = "yumiRapidSystem";
  params.hardware_info.type = "system";
  params.hardware_info.hardware_parameters = {
    {"robot_ip", "127.0.0.1"},
    {"arm_port", std::to_string(port)},
    {"connect_timeout_ms", "500"},
    {"io_timeout_ms", "500"}};
  for (const auto & name : kJoints) {
    hardware_interface::ComponentInfo joint;
    joint.name = name;
    joint.type = "joint";
    joint.command_interfaces = {{"position"}, {"velocity"}};
    joint.state_interfaces = {{"position"}, {"velocity"}};
    params.hardware_info.joints.push_back(joint);
  }
  return params;
}

class ArmMockServer
{
public:
  ArmMockServer()
  {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
      throw std::runtime_error("mock socket failed");
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    if (::bind(listen_fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0 ||
      ::listen(listen_fd_, 1) != 0)
    {
      ::close(listen_fd_);
      throw std::runtime_error("mock bind/listen failed");
    }
    socklen_t address_size = sizeof(address);
    if (::getsockname(
        listen_fd_, reinterpret_cast<sockaddr *>(&address), &address_size) != 0)
    {
      ::close(listen_fd_);
      throw std::runtime_error("mock getsockname failed");
    }
    port_ = ntohs(address.sin_port);
    thread_ = std::thread(&ArmMockServer::run, this);
  }

  ~ArmMockServer()
  {
    stop_.store(true);
    if (listen_fd_ >= 0) {
      ::shutdown(listen_fd_, SHUT_RDWR);
      ::close(listen_fd_);
    }
    condition_.notify_all();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  std::uint16_t port() const {return port_;}

  bool wait_for_command(yumi_rapid_protocol::ArmState & command)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!condition_.wait_for(lock, 1s, [this]() {return command_received_ || failed_;})) {
      return false;
    }
    command = command_;
    return command_received_ && !failed_;
  }

private:
  void run()
  {
    const int client = ::accept(listen_fd_, nullptr, nullptr);
    if (client < 0) {
      if (!stop_.load()) {
        mark_failed();
      }
      return;
    }
    try {
      yumi_rapid_protocol::TcpTransport transport;
      transport.adopt_for_test(client);
      yumi_rapid_protocol::ArmState state;
      state.sequence = 77U;
      for (std::size_t index = 0; index < state.slots.size(); ++index) {
        state.slots[index] = index < yumi_rapid_protocol::kArmJointCount ?
          static_cast<float>(index) * 0.1F : 0.0F;
      }
      transport.send_frame(yumi_rapid_protocol::encode_arm_state(state), 500ms);
      const auto command = yumi_rapid_protocol::decode_arm_state(transport.receive_frame(500ms));
      {
        std::lock_guard<std::mutex> lock(mutex_);
        command_ = command;
        command_received_ = true;
      }
      condition_.notify_all();
      std::unique_lock<std::mutex> lock(mutex_);
      condition_.wait_for(lock, 2s, [this]() {return stop_.load();});
    } catch (...) {
      mark_failed();
    }
  }

  void mark_failed()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      failed_ = true;
    }
    condition_.notify_all();
  }

  int listen_fd_{-1};
  std::uint16_t port_{0};
  std::thread thread_;
  std::atomic<bool> stop_{false};
  std::mutex mutex_;
  std::condition_variable condition_;
  yumi_rapid_protocol::ArmState command_{};
  bool command_received_{false};
  bool failed_{false};
};

}  // namespace

TEST(YumiRapidSystem, AcceptsExactProtocolJointOrder)
{
  yumi_hw::YumiRapidSystem system;
  EXPECT_EQ(system.init(make_params()), hardware_interface::CallbackReturn::SUCCESS);
}

TEST(YumiRapidSystem, RejectsWrongProtocolJointOrder)
{
  auto params = make_params();
  std::swap(params.hardware_info.joints[2], params.hardware_info.joints[6]);
  yumi_hw::YumiRapidSystem system;
  EXPECT_EQ(system.init(params), hardware_interface::CallbackReturn::ERROR);
}

TEST(YumiRapidSystem, RejectsMixedGlobalModes)
{
  yumi_hw::YumiRapidSystem system;
  ASSERT_EQ(system.init(make_params()), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(
    system.prepare_command_mode_switch(
      {"yumi_joint_1_l/position", "yumi_joint_1_r/velocity"}, {}),
    hardware_interface::return_type::ERROR);
  EXPECT_EQ(
    system.prepare_command_mode_switch(
      {"yumi_joint_1_l/position", "yumi_joint_1_r/position"}, {}),
    hardware_interface::return_type::OK);
}

TEST(YumiRapidSystem, CompletesLifecycleAgainstTcpMock)
{
  ArmMockServer server;
  yumi_hw::YumiRapidSystem system;
  ASSERT_EQ(system.init(make_params(server.port())), hardware_interface::CallbackReturn::SUCCESS);
  // ResourceManager normally performs these calls immediately after init().  Keep the
  // returned shared handles alive so the direct component test follows the same path.
  const auto state_interfaces = system.on_export_state_interfaces();
  const auto command_interfaces = system.on_export_command_interfaces();
  ASSERT_EQ(state_interfaces.size(), kJoints.size() * 2U);
  ASSERT_EQ(command_interfaces.size(), kJoints.size() * 2U);
  const rclcpp_lifecycle::State lifecycle_state(0, "test");
  ASSERT_EQ(system.on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system.on_activate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(
    system.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::OK);
  ASSERT_EQ(
    system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    hardware_interface::return_type::OK);

  yumi_rapid_protocol::ArmState command;
  ASSERT_TRUE(server.wait_for_command(command));
  EXPECT_EQ(command.sequence, 77U);
  for (std::size_t index = 0; index < yumi_rapid_protocol::kArmJointCount; ++index) {
    EXPECT_NEAR(command.slots[index], static_cast<float>(index) * 0.1F, 1e-6F);
    EXPECT_NEAR(
      system.get_state<double>(kJoints[index] + "/position"),
      static_cast<double>(index) * 0.1, 1e-5);
  }
  EXPECT_FLOAT_EQ(command.slots[yumi_rapid_protocol::kModeSlot], 10.0F);

  EXPECT_EQ(system.on_deactivate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(system.on_cleanup(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
}
