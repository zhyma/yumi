#ifndef YUMI_RAPID_PROTOCOL__CODEC_HPP_
#define YUMI_RAPID_PROTOCOL__CODEC_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace yumi_rapid_protocol
{

constexpr std::int32_t kJointMessageType = 10;
constexpr std::int32_t kGripperCommandMessageType = 8008;
constexpr std::int32_t kGripperStateMessageType = 8009;
// A single addressed operation. Never interpret legacy 8008 padding as release.
constexpr std::int32_t kGripperActionMessageType = 8010;
constexpr std::size_t kArmSlotCount = 20;
constexpr std::size_t kArmJointCount = 14;
constexpr std::size_t kModeSlot = 14;
constexpr std::size_t kHeaderSize = 12;
constexpr std::size_t kLengthPrefixSize = 4;
constexpr std::size_t kDefaultMaximumFrameSize = 4096;

enum class CommunicationType : std::int32_t
{
  kTopic = 1,
  kServiceRequest = 2,
  kServiceReply = 3,
};

enum class ReplyCode : std::int32_t
{
  kInvalid = 0,
  kSuccess = 1,
  kFailure = 2,
};

enum class ArmMode : std::int32_t
{
  kPosition = 10,
  kVelocity = 15,
};

struct Frame
{
  std::int32_t message_type{};
  CommunicationType communication_type{CommunicationType::kTopic};
  ReplyCode reply_code{ReplyCode::kInvalid};
  std::vector<std::uint8_t> payload;
};

struct ArmState
{
  std::uint32_t sequence{};
  std::array<float, kArmSlotCount> slots{};
};

struct ArmCommand
{
  std::uint32_t sequence{};
  std::array<float, kArmJointCount> joints{};
  ArmMode mode{ArmMode::kPosition};
};

struct GripperState
{
  std::uint32_t sequence{};
  float left{};
  float right{};
};

struct GripperCommand
{
  float left{};
  float right{};
};

class ProtocolError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

std::vector<std::uint8_t> encode_frame(const Frame & frame);
Frame decode_frame(
  const std::vector<std::uint8_t> & bytes,
  std::size_t maximum_frame_size = kDefaultMaximumFrameSize);

Frame encode_arm_state(const ArmState & state);
ArmState decode_arm_state(const Frame & frame);
Frame encode_arm_command(const ArmCommand & command);

Frame encode_gripper_state(const GripperState & state);
GripperState decode_gripper_state(const Frame & frame);
Frame encode_gripper_command(const GripperCommand & command);
GripperCommand decode_gripper_command(const Frame & frame);
// 1 = left, 2 = right. Positive closes, negative opens, exact zero stops holding.
Frame encode_gripper_action(std::uint16_t hand, double effort_newtons);

}  // namespace yumi_rapid_protocol

#endif  // YUMI_RAPID_PROTOCOL__CODEC_HPP_
