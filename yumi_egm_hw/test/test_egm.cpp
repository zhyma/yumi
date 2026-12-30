#include <gtest/gtest.h>
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <array>
#include <chrono>
#include <cmath>
#include <thread>
#include "abb_libegm/egm.pb.h"
#include "pluginlib/class_loader.hpp"
#include "yumi_egm_hw/yumi_egm_system.hpp"
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;
namespace
{
const rclcpp_lifecycle::State state(0, "test");
const rclcpp::Time time_zero(0);
const auto period = rclcpp::Duration::from_seconds(0.004);
unsigned short free_port()
{
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {throw std::runtime_error("test socket unavailable");}
  sockaddr_in addr{}; addr.sin_family = AF_INET; addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {close(fd); throw std::runtime_error("test bind failed");}
  socklen_t size = sizeof(addr); getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &size);
  auto port = ntohs(addr.sin_port); close(fd); return port;
}
hardware_interface::HardwareComponentParams params(unsigned short left, unsigned short right)
{
  hardware_interface::HardwareComponentParams p;
  p.logger = rclcpp::get_logger("egm_test");
  p.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  p.hardware_info.name = "yumiEgmSystem"; p.hardware_info.type = "system";
  p.hardware_info.hardware_parameters = {{"robot_ip", "127.0.0.1"},
    {"egm_left_port", std::to_string(left)}, {"egm_right_port", std::to_string(right)},
    {"activation_timeout_ms", "80"}, {"feedback_timeout_ms", "100"}, {"command_timeout_ms", "50"}};
  for (int i = 0; i < 14; ++i) {
    hardware_interface::ComponentInfo j;
    j.name = "yumi_joint_" + std::to_string(i % 7 + 1) + (i < 7 ? "_l" : "_r"); j.type = "joint";
    j.command_interfaces = {{"position"}}; j.state_interfaces = {{"position"}, {"velocity"}};
    auto & limit = p.hardware_info.limits[j.name];
    limit.has_position_limits = true;
    limit.min_position = -2.; limit.max_position = 2.;
    limit.has_velocity_limits = true; limit.max_velocity = 1.;
    p.hardware_info.joints.push_back(j);
  }
  return p;
}
class EgmTest : public ::testing::Test
{
protected:
  virtual bool velocity_enabled() const {return false;}
  virtual double speed_limit() const {return yumi_egm_hw::kDefaultMaxSpeedDegS;}
  void SetUp() override
  {
    ports = {free_port(), free_port()};
    while (ports[1] == ports[0]) {ports[1] = free_port();}
    auto p = params(ports[0], ports[1]);
    if (speed_limit() != yumi_egm_hw::kDefaultMaxSpeedDegS) {
      p.hardware_info.hardware_parameters["max_speed_deg_s"] = std::to_string(speed_limit());
    }
    if (velocity_enabled()) {
      p.hardware_info.hardware_parameters["egm_velocity"] = "true";
      p.hardware_info.hardware_parameters["handover_ms"] = "2";
      for (auto & joint : p.hardware_info.joints) {joint.command_interfaces.push_back({"velocity"});}
      auto & bounds = p.hardware_info.limits["yumi_joint_3_l"];
      bounds.has_position_limits = true;
      bounds.min_position = -1.0; bounds.max_position = 3.00001 * M_PI / 180;
    }
    ASSERT_EQ(system.init(p), CallbackReturn::SUCCESS);
    states = system.on_export_state_interfaces(); commands = system.on_export_command_interfaces();
    ASSERT_EQ(states.size(), 28U); ASSERT_EQ(commands.size(), velocity_enabled() ? 28U : 14U);
    ASSERT_EQ(system.on_configure(state), CallbackReturn::SUCCESS);
    for (auto & fd : fds) {fd = socket(AF_INET, SOCK_DGRAM, 0); ASSERT_GE(fd, 0);}
  }
  void TearDown() override {system.on_cleanup(state); for (auto fd : fds) {if (fd >= 0) {close(fd);}}}
  abb::egm::EgmRobot message(int arm, unsigned seq, bool running = true)
  {
    abb::egm::EgmRobot msg;
    msg.mutable_header()->set_seqno(seq);
    msg.mutable_header()->set_mtype(abb::egm::EgmHeader::MSGTYPE_DATA);
    for (int j = 0; j < 6; ++j) {msg.mutable_feedback()->mutable_joints()->add_joints(arm * 10 + j + 1);}
    msg.mutable_feedback()->mutable_externaljoints()->add_joints(arm * 10 + 7);
    msg.mutable_motorstate()->set_state(abb::egm::EgmMotorState::MOTORS_ON);
    msg.mutable_mcistate()->set_state(running ? abb::egm::EgmMCIState::MCI_RUNNING : abb::egm::EgmMCIState::MCI_STOPPED);
    msg.mutable_rapidexecstate()->set_state(abb::egm::EgmRapidCtrlExecState::RAPID_RUNNING);
    return msg;
  }
  void send(int arm, const std::string & bytes)
  {
    sockaddr_in addr{}; addr.sin_family = AF_INET; addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); addr.sin_port = htons(ports[arm]);
    ASSERT_EQ(sendto(fds[arm], bytes.data(), bytes.size(), 0, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)), static_cast<ssize_t>(bytes.size()));
  }
  bool receive(int arm, abb::egm::EgmSensor & reply, int wait = 30)
  {
    pollfd p{fds[arm], POLLIN, 0};
    if (poll(&p, 1, wait) <= 0) {return false;}
    char bytes[8192]; auto size = recv(fds[arm], bytes, sizeof(bytes), 0);
    return size > 0 && reply.ParseFromArray(bytes, size);
  }
  void pair(unsigned seq)
  {
    for (int a = 0; a < 2; ++a) {send(a, message(a, seq).SerializeAsString()); ASSERT_TRUE(receive(a, replies[a]));}
  }
  void activate() {pair(1); ASSERT_EQ(system.on_activate(state), CallbackReturn::SUCCESS);}
  std::array<unsigned short, 2> ports{};
  std::array<int, 2> fds{-1, -1};
  std::array<abb::egm::EgmSensor, 2> replies;
  yumi_egm_hw::YumiEgmSystem system;
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> states;
  std::vector<hardware_interface::CommandInterface::SharedPtr> commands;
};
TEST(EgmConfiguration, RejectsVelocityCommandsAndInvalidPorts)
{
  auto p = params(6510, 6511); p.hardware_info.joints[0].command_interfaces.push_back({"velocity"});
  yumi_egm_hw::YumiEgmSystem a; EXPECT_EQ(a.init(p), CallbackReturn::ERROR);
  p = params(6510, 6510); yumi_egm_hw::YumiEgmSystem b; EXPECT_EQ(b.init(p), CallbackReturn::ERROR);
  p = params(6510, 6511); p.hardware_info.hardware_parameters["egm_left_port"] = "65536";
  yumi_egm_hw::YumiEgmSystem c; EXPECT_EQ(c.init(p), CallbackReturn::ERROR);
}
TEST(EgmPlugin, Loads)
{
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader("hardware_interface", "hardware_interface::SystemInterface");
  EXPECT_NE(loader.createSharedInstance("yumi_egm_hw/YumiEgmSystem"), nullptr);
}
TEST_F(EgmTest, MapsEveryAxisAndHoldsInitialFeedback)
{
  activate(); ASSERT_EQ(system.read(time_zero, period), return_type::OK);
  // The fixture labels raw robot axes 1..6 and external axis 7 independently.
  for (int a = 0; a < 2; ++a) {
    for (int j = 0; j < 7; ++j) {
      auto key = "yumi_joint_" + std::to_string(j + 1) + (a == 0 ? "_l/position" : "_r/position");
      EXPECT_NEAR(system.get_state<double>(key), (a * 10 + j + 1) * M_PI / 180, 1e-10);
    }
    EXPECT_FALSE(replies[a].has_speedref());
    for (int j = 0; j < 6; ++j) {EXPECT_DOUBLE_EQ(replies[a].planned().joints().joints(j), a * 10 + j + 1);}
    EXPECT_DOUBLE_EQ(replies[a].planned().externaljoints().joints(0), a * 10 + 7);
  }
  EXPECT_EQ(system.prepare_command_mode_switch({"yumi_joint_1_l/velocity"}, {}), return_type::ERROR);
}
TEST_F(EgmTest, RequiresBothRunningArms)
{
  send(0, message(0, 1).SerializeAsString()); ASSERT_TRUE(receive(0, replies[0]));
  send(1, message(1, 1, false).SerializeAsString()); ASSERT_TRUE(receive(1, replies[1]));
  EXPECT_EQ(system.on_activate(state), CallbackReturn::ERROR);
}
TEST_F(EgmTest, CommandsEachNamedAxisInChainOrderWithoutCrossTalk)
{
  activate();
  // Exercise the application order, but inspect the actual protobuf fields directly.
  const std::array<int, 7> chain{1, 2, 7, 3, 4, 5, 6};
  unsigned seq = 2;
  for (int arm = 0; arm < 2; ++arm) {
    for (int axis : chain) {
      const auto key = "yumi_joint_" + std::to_string(axis) +
        (arm == 0 ? "_l/position" : "_r/position");
      SCOPED_TRACE(key);
      ASSERT_EQ(system.prepare_command_mode_switch({key}, {}), return_type::OK);
      ASSERT_EQ(system.perform_command_mode_switch({key}, {}), return_type::OK);
      const double target = arm * 10 + axis + 1.0;
      system.set_command(key, target * M_PI / 180.0);
      ASSERT_EQ(system.write(time_zero, period), return_type::OK);
      std::this_thread::sleep_for(4ms);
      pair(seq++);
      for (int a = 0; a < 2; ++a) {
        const auto & plan = replies[a].planned();
        ASSERT_EQ(plan.joints().joints_size(), 6);
        ASSERT_EQ(plan.externaljoints().joints_size(), 1);
        for (int n = 1; n <= 7; ++n) {
          const double value = n == 7 ? plan.externaljoints().joints(0) :
            plan.joints().joints(n - 1);
          const double initial = 10 * a + n;
          if (a == arm && n == axis) {
            EXPECT_GT(value, initial);
            EXPECT_LE(value, initial + speed_limit() * 0.020 + 1e-9);  // dt capped at 20 ms.
          } else {
            EXPECT_NEAR(value, initial, 1e-10);
          }
        }
      }
      ASSERT_EQ(system.prepare_command_mode_switch({}, {key}), return_type::OK);
      ASSERT_EQ(system.perform_command_mode_switch({}, {key}), return_type::OK);
    }
  }
}
TEST_F(EgmTest, FeedbackTimeoutStopsBothChannelsAndLatches)
{
  activate(); std::this_thread::sleep_for(130ms);
  EXPECT_EQ(system.read(time_zero, period), return_type::ERROR);
  for (int a = 0; a < 2; ++a) {send(a, message(a, 2).SerializeAsString()); EXPECT_FALSE(receive(a, replies[a]));}
  EXPECT_EQ(system.on_activate(state), CallbackReturn::ERROR);
}
TEST_F(EgmTest, StaleCommandsStopRepliesEvenWithFreshFeedback)
{
  activate();
  ASSERT_EQ(system.prepare_command_mode_switch({"yumi_joint_1_l/position"}, {}), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch({}, {}), return_type::OK);
  for (unsigned seq = 2; seq < 6; ++seq) {std::this_thread::sleep_for(8ms); pair(seq);}
  std::this_thread::sleep_for(30ms);
  send(0, message(0, 6).SerializeAsString()); EXPECT_FALSE(receive(0, replies[0]));
  EXPECT_EQ(system.write(time_zero, period), return_type::ERROR);
}
TEST_F(EgmTest, DuplicatesAndMalformedPacketsDoNotRefreshFeedback)
{
  activate();
  send(0, "invalid protobuf"); EXPECT_FALSE(receive(0, replies[0], 10));
  for (int n = 0; n < 4; ++n) {
    send(0, message(0, 1).SerializeAsString());
    EXPECT_FALSE(receive(0, replies[0], 25));
  }
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(system.read(time_zero, period), return_type::ERROR);
}
TEST_F(EgmTest, SessionRestartDoesNotReplayCommands)
{
  activate(); send(0, message(0, 0).SerializeAsString());
  EXPECT_FALSE(receive(0, replies[0])); EXPECT_EQ(system.read(time_zero, period), return_type::ERROR);
}
TEST_F(EgmTest, NonfiniteCommandFaultsBothArms)
{
  activate(); ASSERT_EQ(system.prepare_command_mode_switch({"yumi_joint_1_l/position"}, {}), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch({}, {}), return_type::OK);
  system.set_command("yumi_joint_1_l/position", std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(system.write(time_zero, period), return_type::ERROR);
}

class VelocityTest : public EgmTest
{
protected:
  bool velocity_enabled() const override {return true;}
  void start(const std::string & key, double value)
  {
    activate();
    std::this_thread::sleep_for(4ms);
    pair(2);
    ASSERT_EQ(system.prepare_command_mode_switch({key}, {}), return_type::OK);
    ASSERT_EQ(system.perform_command_mode_switch({key}, {}), return_type::OK);
    system.set_command(key, value);
    ASSERT_EQ(system.write(time_zero, period), return_type::OK);
  }
};

TEST(EgmConfiguration, RequiresExplicitMatchingLocalAddress)
{
  auto p = params(16510, 16511);
  p.hardware_info.hardware_parameters["robot_ip"] = "192.0.2.1";
  yumi_egm_hw::YumiEgmSystem plugin;
  EXPECT_EQ(plugin.init(p), CallbackReturn::ERROR);
}

TEST_F(VelocityTest, RejectsMixedModesAndClearsSpeedOnRelease)
{
  const std::string key = "yumi_joint_7_r/velocity";
  start(key, -0.02);
  std::this_thread::sleep_for(4ms);
  pair(3);
  ASSERT_TRUE(replies[1].has_speedref());
  EXPECT_LT(replies[1].speedref().externaljoints().joints(0), 0.);
  EXPECT_DOUBLE_EQ(replies[0].speedref().externaljoints().joints(0), 0.);
  EXPECT_EQ(system.prepare_command_mode_switch({"yumi_joint_1_l/position"}, {}), return_type::ERROR);
  ASSERT_EQ(system.prepare_command_mode_switch({}, {key}), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch({}, {key}), return_type::OK);
  pair(4);
  for (const auto & r : replies) {EXPECT_FALSE(r.has_speedref());}
  std::this_thread::sleep_for(4ms);
  pair(5);
  ASSERT_EQ(system.prepare_command_mode_switch({key}, {}), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch({key}, {}), return_type::OK);
  ASSERT_EQ(system.write(time_zero, period), return_type::OK);
  pair(6);
  EXPECT_DOUBLE_EQ(replies[1].speedref().externaljoints().joints(0), 0.);
}

TEST_F(VelocityTest, LimitViolationLatchesBothArms)
{
  start("yumi_joint_3_l/velocity", 0.05);
  std::this_thread::sleep_for(6ms);
  for (int a : {0, 1}) {
    send(a, message(a, 3).SerializeAsString());
    EXPECT_FALSE(receive(a, replies[a]));
  }
  EXPECT_EQ(system.read(time_zero, period), return_type::ERROR);
}

TEST_F(VelocityTest, NonFiniteSpeedRejected)
{
  const std::string key = "yumi_joint_6_l/velocity";
  start(key, 0.0);
  system.set_command(key, std::numeric_limits<double>::infinity());
  EXPECT_EQ(system.write(time_zero, period), return_type::ERROR);
  EXPECT_EQ(system.read(time_zero, period), return_type::ERROR);
}

TEST_F(VelocityTest, StaleWriteBrakesAndCannotResume)
{
  start("yumi_joint_1_r/velocity", 0.05);
  std::this_thread::sleep_for(5ms);
  pair(3);
  EXPECT_GT(replies[1].speedref().joints().joints(0), 0);
  // Feedback remains current while the producer stops writing.
  for (unsigned seq = 4; seq < 26; ++seq) {
    std::this_thread::sleep_for(6ms);
    pair(seq);
  }
  EXPECT_DOUBLE_EQ(replies[1].speedref().joints().joints(0), 0.);
  EXPECT_EQ(system.write(time_zero, period), return_type::DEACTIVATE);
}

TEST(EgmConfiguration, AcceptsExplicitInterfaceAndRejectsMissingLimits)
{
  auto p = params(16510, 16511);
  p.hardware_info.hardware_parameters["robot_ip"] = "192.0.2.1";
  p.hardware_info.hardware_parameters["egm_local_ip"] = "192.0.2.2";
  yumi_egm_hw::YumiEgmSystem valid;
  EXPECT_EQ(valid.init(p), CallbackReturn::SUCCESS);  // Configuration only. No sockets.
  p.hardware_info.limits.erase("yumi_joint_7_r");
  yumi_egm_hw::YumiEgmSystem incomplete;
  EXPECT_EQ(incomplete.init(p), CallbackReturn::ERROR);
}

TEST_F(VelocityTest, AcceptsSmallDriftBeforeHandover)
{
  activate();
  std::this_thread::sleep_for(4ms);
  auto m = message(0, 2);
  m.mutable_feedback()->mutable_joints()->set_joints(0, 1.04);
  send(0, m.SerializeAsString());
  ASSERT_TRUE(receive(0, replies[0]));
  send(1, message(1, 2).SerializeAsString());
  ASSERT_TRUE(receive(1, replies[1]));
  EXPECT_EQ(system.prepare_command_mode_switch({"yumi_joint_1_l/velocity"}, {}), return_type::OK);
}

TEST_F(VelocityTest, KeepsIndependentHandoverOffsetLimit)
{
  activate();
  std::this_thread::sleep_for(4ms);
  auto m = message(0, 2);
  m.mutable_feedback()->mutable_joints()->set_joints(0, 1.06);
  send(0, m.SerializeAsString());
  ASSERT_TRUE(receive(0, replies[0]));
  send(1, message(1, 2).SerializeAsString());
  ASSERT_TRUE(receive(1, replies[1]));
  EXPECT_EQ(system.prepare_command_mode_switch({"yumi_joint_1_l/velocity"}, {}), return_type::ERROR);
}

// Use the same hardware override for both command families. With no override
// the plugin must also accept the full shared limit in velocity mode.
class SharedSpeedTest : public VelocityTest, public ::testing::WithParamInterface<double>
{
protected:
  double speed_limit() const override {return GetParam();}
};

TEST_P(SharedSpeedTest, AcceptsLimitAndLatchesBrakeAboveIt)
{
  const std::string key = "yumi_joint_1_l/velocity";
  ASSERT_NO_FATAL_FAILURE(start(key, speed_limit() * (M_PI / 180.)));
  system.set_command(key, (speed_limit() + 0.1) * (M_PI / 180.));
  EXPECT_EQ(system.write(time_zero, period), return_type::DEACTIVATE);
  system.set_command(key, 0.);
  EXPECT_EQ(system.write(time_zero, period), return_type::DEACTIVATE);
}

INSTANTIATE_TEST_SUITE_P(DefaultAndOverride, SharedSpeedTest,
  ::testing::Values(yumi_egm_hw::kDefaultMaxSpeedDegS, 6.0));

class PositionSpeedTest : public EgmTest, public ::testing::WithParamInterface<double>
{
protected:
  double speed_limit() const override {return GetParam();}
};

TEST_P(PositionSpeedTest, LimitsPositionReferenceAtTheSameRate)
{
  activate();
  const std::string key = "yumi_joint_1_l/position";
  ASSERT_EQ(system.prepare_command_mode_switch({key}, {}), return_type::OK);
  ASSERT_EQ(system.perform_command_mode_switch({key}, {}), return_type::OK);
  system.set_command(key, 1.0);
  ASSERT_EQ(system.write(time_zero, period), return_type::OK);
  // Exceed the 20 ms step cap so the expected change is independent of jitter.
  std::this_thread::sleep_for(24ms);
  pair(2);
  EXPECT_NEAR(replies[0].planned().joints().joints(0), 1.0 + speed_limit() * 0.020, 1e-9);
}

INSTANTIATE_TEST_SUITE_P(DefaultAndOverride, PositionSpeedTest,
  ::testing::Values(yumi_egm_hw::kDefaultMaxSpeedDegS, 6.0));

TEST_F(VelocityTest, BrakingReachesZeroBeforeHardwareDeactivation)
{
  start("yumi_joint_1_l/velocity", 0.05);
  for (unsigned seq = 3; seq <= 6; ++seq) {
    std::this_thread::sleep_for(4ms);
    pair(seq);
  }
  const double initial = replies[0].speedref().joints().joints(0);
  ASSERT_GT(initial, 0.);
  system.set_command("yumi_joint_1_l/velocity", 1.);
  EXPECT_EQ(system.write(time_zero, period), return_type::OK);
  auto result = return_type::OK;
  double previous = initial;
  for (unsigned seq = 7; seq <= 20 && result == return_type::OK; ++seq) {
    std::this_thread::sleep_for(4ms);
    pair(seq);
    const double current = replies[0].speedref().joints().joints(0);
    EXPECT_LE(current, previous);
    EXPECT_GE(current, 0.);
    result = system.write(time_zero, period);
    if (current > 0.) {EXPECT_EQ(result, return_type::OK);}
    previous = current;
  }
  EXPECT_EQ(result, return_type::DEACTIVATE);
  EXPECT_DOUBLE_EQ(previous, 0.);
}

TEST_F(VelocityTest, MissingFeedbackFrameBrakes)
{
  start("yumi_joint_1_l/velocity", 0.02);
  pair(4);
  EXPECT_EQ(system.write(time_zero, period), return_type::DEACTIVATE);
  EXPECT_DOUBLE_EQ(replies[0].speedref().joints().joints(0), 0.);
}

TEST_F(VelocityTest, TrackingErrorBrakesThenFaultsBothArms)
{
  start("yumi_joint_1_l/velocity", 0.);
  auto m = message(0, 3);
  m.mutable_feedback()->mutable_joints()->set_joints(0, 1.30);
  send(0, m.SerializeAsString());
  ASSERT_TRUE(receive(0, replies[0]));
  EXPECT_EQ(system.write(time_zero, period), return_type::DEACTIVATE);
  m.mutable_header()->set_seqno(4);
  m.mutable_feedback()->mutable_joints()->set_joints(0, 1.46);
  send(0, m.SerializeAsString());
  EXPECT_FALSE(receive(0, replies[0]));
  EXPECT_EQ(system.read(time_zero, period), return_type::ERROR);
}

TEST_F(VelocityTest, StoppedArmLocksBothChannels)
{
  start("yumi_joint_6_l/velocity", 0.02);
  pair(3);
  send(1, message(1, 4, false).SerializeAsString());
  EXPECT_FALSE(receive(1, replies[1]));
  send(0, message(0, 4).SerializeAsString());
  EXPECT_FALSE(receive(0, replies[0]));
  EXPECT_EQ(system.read(time_zero, period), return_type::ERROR);
}
}
