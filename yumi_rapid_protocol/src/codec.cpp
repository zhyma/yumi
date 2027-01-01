#include "yumi_rapid_protocol/codec.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <string>

namespace yumi_rapid_protocol
{
namespace
{

void append_u32(std::vector<std::uint8_t> & output, std::uint32_t value)
{
  output.push_back(static_cast<std::uint8_t>(value & 0xffU));
  output.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xffU));
  output.push_back(static_cast<std::uint8_t>((value >> 16U) & 0xffU));
  output.push_back(static_cast<std::uint8_t>((value >> 24U) & 0xffU));
}

void append_i32(std::vector<std::uint8_t> & output, std::int32_t value)
{
  append_u32(output, static_cast<std::uint32_t>(value));
}

void append_float(std::vector<std::uint8_t> & output, float value)
{
  static_assert(sizeof(float) == sizeof(std::uint32_t), "Float4 requires a 32-bit float");
  std::uint32_t bits{};
  std::memcpy(&bits, &value, sizeof(bits));
  append_u32(output, bits);
}

std::uint32_t read_u32(const std::vector<std::uint8_t> & input, std::size_t & offset)
{
  if (offset + sizeof(std::uint32_t) > input.size()) {
    throw ProtocolError("truncated 32-bit field");
  }
  const std::uint32_t result =
    static_cast<std::uint32_t>(input[offset]) |
    (static_cast<std::uint32_t>(input[offset + 1]) << 8U) |
    (static_cast<std::uint32_t>(input[offset + 2]) << 16U) |
    (static_cast<std::uint32_t>(input[offset + 3]) << 24U);
  offset += sizeof(std::uint32_t);
  return result;
}

std::int32_t read_i32(const std::vector<std::uint8_t> & input, std::size_t & offset)
{
  return static_cast<std::int32_t>(read_u32(input, offset));
}

float read_float(const std::vector<std::uint8_t> & input, std::size_t & offset)
{
  const std::uint32_t bits = read_u32(input, offset);
  float result{};
  std::memcpy(&result, &bits, sizeof(result));
  return result;
}

void require_type_and_payload(
  const Frame & frame, std::int32_t expected_type, std::size_t expected_payload)
{
  if (frame.message_type != expected_type) {
    throw ProtocolError("unexpected message type " + std::to_string(frame.message_type));
  }
  if (frame.payload.size() != expected_payload) {
    throw ProtocolError("unexpected payload size " + std::to_string(frame.payload.size()));
  }
}

}  // namespace

std::vector<std::uint8_t> encode_frame(const Frame & frame)
{
  const std::size_t frame_length = kHeaderSize + frame.payload.size();
  if (frame_length > std::numeric_limits<std::uint32_t>::max()) {
    throw ProtocolError("frame is too large");
  }
  std::vector<std::uint8_t> output;
  output.reserve(kLengthPrefixSize + frame_length);
  append_u32(output, static_cast<std::uint32_t>(frame_length));
  append_i32(output, frame.message_type);
  append_i32(output, static_cast<std::int32_t>(frame.communication_type));
  append_i32(output, static_cast<std::int32_t>(frame.reply_code));
  output.insert(output.end(), frame.payload.begin(), frame.payload.end());
  return output;
}

Frame decode_frame(const std::vector<std::uint8_t> & bytes, std::size_t maximum_frame_size)
{
  if (bytes.size() < kLengthPrefixSize) {
    throw ProtocolError("missing frame length");
  }
  std::size_t offset = 0;
  const std::uint32_t frame_length = read_u32(bytes, offset);
  if (frame_length < kHeaderSize) {
    throw ProtocolError("frame length is smaller than the header");
  }
  if (frame_length > maximum_frame_size) {
    throw ProtocolError("frame exceeds configured maximum");
  }
  if (bytes.size() != kLengthPrefixSize + frame_length) {
    throw ProtocolError("wire size does not match frame length");
  }

  Frame frame;
  frame.message_type = read_i32(bytes, offset);
  frame.communication_type = static_cast<CommunicationType>(read_i32(bytes, offset));
  frame.reply_code = static_cast<ReplyCode>(read_i32(bytes, offset));
  frame.payload.assign(bytes.begin() + static_cast<std::ptrdiff_t>(offset), bytes.end());
  return frame;
}

Frame encode_arm_state(const ArmState & state)
{
  Frame frame{kJointMessageType, CommunicationType::kTopic, ReplyCode::kInvalid, {}};
  frame.payload.reserve(sizeof(std::uint32_t) + kArmSlotCount * sizeof(float));
  append_u32(frame.payload, state.sequence);
  for (const float value : state.slots) {
    append_float(frame.payload, value);
  }
  return frame;
}

ArmState decode_arm_state(const Frame & frame)
{
  require_type_and_payload(
    frame, kJointMessageType, sizeof(std::uint32_t) + kArmSlotCount * sizeof(float));
  ArmState state;
  std::size_t offset = 0;
  state.sequence = read_u32(frame.payload, offset);
  for (float & value : state.slots) {
    value = read_float(frame.payload, offset);
  }
  return state;
}

Frame encode_arm_command(const ArmCommand & command)
{
  ArmState wire;
  wire.sequence = command.sequence;
  std::copy(command.joints.begin(), command.joints.end(), wire.slots.begin());
  wire.slots[kModeSlot] = static_cast<float>(command.mode);
  Frame frame = encode_arm_state(wire);
  frame.communication_type = CommunicationType::kServiceRequest;
  return frame;
}

Frame encode_gripper_state(const GripperState & state)
{
  Frame frame{kGripperStateMessageType, CommunicationType::kTopic, ReplyCode::kInvalid, {}};
  frame.payload.reserve(sizeof(std::uint32_t) + 2U * sizeof(float));
  append_u32(frame.payload, state.sequence);
  append_float(frame.payload, state.left);
  append_float(frame.payload, state.right);
  return frame;
}

GripperState decode_gripper_state(const Frame & frame)
{
  require_type_and_payload(frame, kGripperStateMessageType, 3U * sizeof(std::uint32_t));
  GripperState state;
  std::size_t offset = 0;
  state.sequence = read_u32(frame.payload, offset);
  state.left = read_float(frame.payload, offset);
  state.right = read_float(frame.payload, offset);
  return state;
}

Frame encode_gripper_action(std::uint16_t hand, double effort_newtons)
{
  if (hand != 1 && hand != 2) {
    throw ProtocolError("expected gripper 1 (left) or 2 (right)");
  }
  if (!std::isfinite(effort_newtons) || std::abs(effort_newtons) > 20.0) {
    throw ProtocolError("gripper effort must be finite and within +/-20 N");
  }
  // Match Hand_SetHoldForce's 0.1 N steps. Never round a grip into a release.
  const auto tenths = static_cast<std::int32_t>(std::round(effort_newtons * 10.0));
  if (tenths == 0 && effort_newtons != 0.0) {
    throw ProtocolError("nonzero gripper effort rounds to zero");
  }
  Frame frame{kGripperActionMessageType, CommunicationType::kTopic, ReplyCode::kInvalid, {}};
  append_i32(frame.payload, hand);
  append_i32(frame.payload, tenths);
  return frame;
}

Frame encode_gripper_command(const GripperCommand & command)
{
  Frame frame{kGripperCommandMessageType, CommunicationType::kTopic, ReplyCode::kInvalid, {}};
  frame.payload.reserve(2U * sizeof(float));
  append_float(frame.payload, command.left);
  append_float(frame.payload, command.right);
  return frame;
}

GripperCommand decode_gripper_command(const Frame & frame)
{
  require_type_and_payload(frame, kGripperCommandMessageType, 2U * sizeof(float));
  GripperCommand command;
  std::size_t offset = 0;
  command.left = read_float(frame.payload, offset);
  command.right = read_float(frame.payload, offset);
  return command;
}

}  // namespace yumi_rapid_protocol
