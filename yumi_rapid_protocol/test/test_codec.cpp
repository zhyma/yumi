#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "yumi_rapid_protocol/codec.hpp"

namespace yrp = yumi_rapid_protocol;

TEST(Codec, ArmStateHasExactWireShape)
{
  yrp::ArmState state;
  state.sequence = 0x01020304U;
  for (std::size_t index = 0; index < state.slots.size(); ++index) {
    state.slots[index] = static_cast<float>(index) + 0.5F;
  }
  const auto wire = yrp::encode_frame(yrp::encode_arm_state(state));
  ASSERT_EQ(wire.size(), 100U);
  EXPECT_EQ(wire[0], 96U);
  EXPECT_EQ(wire[4], 10U);
  EXPECT_EQ(wire[16], 0x04U);
  EXPECT_EQ(wire[17], 0x03U);
  EXPECT_EQ(wire[18], 0x02U);
  EXPECT_EQ(wire[19], 0x01U);

  const auto decoded = yrp::decode_arm_state(yrp::decode_frame(wire));
  EXPECT_EQ(decoded.sequence, state.sequence);
  EXPECT_EQ(decoded.slots, state.slots);
}

TEST(Codec, ArmCommandPlacesGlobalModeInSlotFourteen)
{
  yrp::ArmCommand command;
  command.sequence = 42U;
  command.mode = yrp::ArmMode::kVelocity;
  for (std::size_t index = 0; index < command.joints.size(); ++index) {
    command.joints[index] = static_cast<float>(index + 1U);
  }
  const auto frame = yrp::encode_arm_command(command);
  EXPECT_EQ(frame.communication_type, yrp::CommunicationType::kServiceRequest);
  const auto decoded = yrp::decode_arm_state(frame);
  EXPECT_FLOAT_EQ(decoded.slots[14], 15.0F);
  for (std::size_t index = 15; index < decoded.slots.size(); ++index) {
    EXPECT_FLOAT_EQ(decoded.slots[index], 0.0F);
  }
}

TEST(Codec, GripperStateUsesSequenceLeftRightWireOrder)
{
  const yrp::GripperState expected{0x10203040U, 1.25F, -2.5F};
  const auto wire = yrp::encode_frame(yrp::encode_gripper_state(expected));
  ASSERT_EQ(wire.size(), 28U);
  const auto actual = yrp::decode_gripper_state(yrp::decode_frame(wire));
  EXPECT_EQ(actual.sequence, expected.sequence);
  EXPECT_FLOAT_EQ(actual.left, expected.left);
  EXPECT_FLOAT_EQ(actual.right, expected.right);
}

TEST(Codec, GripperActionsAddressOneHandAndPreserveEveryRequest)
{
  const auto wire = [](std::uint16_t side, double force) {
      return yrp::encode_frame(yrp::encode_gripper_action(side, force));
    };
  const std::vector<std::uint8_t> left{
    20, 0, 0, 0, 0x4a, 0x1f, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0,
    1, 0, 0, 0, 30, 0, 0, 0};
  auto right = left;
  right[16] = 2;
  EXPECT_EQ(wire(1, 3), left);
  EXPECT_EQ(wire(2, 3), right);
  EXPECT_EQ(wire(1, 3), left);
  right[20] = 0;
  EXPECT_EQ(wire(2, 0), right);
  EXPECT_EQ(wire(2, -0.0), right);
  EXPECT_EQ(wire(1, 20)[20], 200);
  EXPECT_EQ(wire(2, 0.15)[20], 2);
  right[20] = 56;
  right[21] = right[22] = right[23] = 255;
  EXPECT_EQ(wire(2, -20), right);
}

TEST(Codec, RejectsInvalidHandAndEffortBeforeSending)
{
  EXPECT_THROW(yrp::encode_gripper_action(0, 3), yrp::ProtocolError);
  EXPECT_THROW(yrp::encode_gripper_action(3, 0), yrp::ProtocolError);
  for (double effort : {0.04, -0.04, 20.01, -20.01, 999.0,
    std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
  {
    EXPECT_THROW(yrp::encode_gripper_action(1, effort), yrp::ProtocolError);
  }
}

TEST(Codec, RejectsMalformedDataAndPreservesFloatPayloads)
{
  EXPECT_THROW(yrp::decode_frame({0x0b, 0, 0, 0}), yrp::ProtocolError);
  yrp::GripperCommand command{std::numeric_limits<float>::quiet_NaN(), 0.0F};
  const auto decoded_command = yrp::decode_gripper_command(yrp::encode_gripper_command(command));
  EXPECT_TRUE(std::isnan(decoded_command.left));

  auto wire = yrp::encode_frame(yrp::encode_gripper_command({1.0F, 2.0F}));
  wire.pop_back();
  EXPECT_THROW(yrp::decode_frame(wire), yrp::ProtocolError);
}

TEST(Codec, RejectsWrongTypeAndPayloadSize)
{
  const yrp::Frame wrong_type{999, yrp::CommunicationType::kTopic, yrp::ReplyCode::kInvalid, {}};
  EXPECT_THROW(yrp::decode_gripper_state(wrong_type), yrp::ProtocolError);
  yrp::Frame short_state{
    yrp::kGripperStateMessageType, yrp::CommunicationType::kTopic,
    yrp::ReplyCode::kInvalid, std::vector<std::uint8_t>(8U)};
  EXPECT_THROW(yrp::decode_gripper_state(short_state), yrp::ProtocolError);
}
