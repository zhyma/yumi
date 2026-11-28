#!/usr/bin/env python3
"""Run a relative move and return on the YuMi right wrist (axis 6)."""

import argparse
import math
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


JOINT = "yumi_joint_6_r"
JOINTS = [
    "yumi_joint_1_l", "yumi_joint_2_l", "yumi_joint_7_l", "yumi_joint_3_l",
    "yumi_joint_4_l", "yumi_joint_5_l", "yumi_joint_6_l", "yumi_joint_1_r",
    "yumi_joint_2_r", "yumi_joint_7_r", "yumi_joint_3_r", "yumi_joint_4_r",
    "yumi_joint_5_r", "yumi_joint_6_r",
]
ACTION = "/yumi/joint_traj_pos_controller_both/follow_joint_trajectory"
MOVE_SECONDS = 8


class WristTest(Node):
    def __init__(self):
        super().__init__("yumi_right_wrist_test")
        self.position = None
        self.arm_positions = None
        self.position_received_at = 0.0
        self.pending_goal = None
        self.client = ActionClient(self, FollowJointTrajectory, ACTION)
        self.create_subscription(
            JointState, "/joint_states", self.on_state, qos_profile_sensor_data
        )

    def on_state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        value = positions.get(JOINT, math.nan)
        self.position = value if msg.name.count(JOINT) == 1 and math.isfinite(value) else None
        self.arm_positions = (
            [positions[name] for name in JOINTS]
            if all(name in positions and math.isfinite(positions[name]) for name in JOINTS)
            else None
        )
        self.position_received_at = time.monotonic()

    def wait_until(self, condition, message):
        deadline = time.monotonic() + 5
        while not condition():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError(message)
            rclpy.spin_once(self, timeout_sec=min(remaining, 0.1))

    def fresh_position(self):
        self.position = None
        self.arm_positions = None
        self.wait_until(lambda: self.position is not None, f"No valid feedback for {JOINT}")
        if self.arm_positions is None:
            raise RuntimeError("No complete YuMi arm feedback")
        return self.position, self.arm_positions

    def wait_result(self, future, timeout, message):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(message)
        return future.result()

    def move(self, positions, seconds=MOVE_SECONDS):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        point = JointTrajectoryPoint(
            positions=positions,
            velocities=[0.0] * len(JOINTS),
            time_from_start=Duration(sec=seconds),
        )
        goal.trajectory.points = [point]

        self.pending_goal = self.client.send_goal_async(goal)
        handle = self.wait_result(self.pending_goal, 3, "No response to the trajectory goal")
        if not handle.accepted:
            self.pending_goal = None
            raise RuntimeError("The trajectory controller rejected the goal")
        result = self.wait_result(
            handle.get_result_async(), seconds + 5, "Trajectory result timed out"
        )
        self.pending_goal = None
        if (
            result.status != GoalStatus.STATUS_SUCCEEDED
            or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL
        ):
            raise RuntimeError(
                f"Trajectory failed (status {result.status}, code {result.result.error_code}): "
                f"{result.result.error_string}"
            )
        actual, _ = self.fresh_position()
        print(f"Feedback after move: {math.degrees(actual):+.2f} deg", flush=True)

    def dwell(self, seconds):
        start = time.monotonic()
        deadline = start + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=min(max(0.0, deadline - time.monotonic()), 0.1))
        print(f"Held target for {time.monotonic() - start:.3f} s", flush=True)

    def cancel_pending(self):
        if self.pending_goal is None:
            return
        try:
            handle = self.wait_result(self.pending_goal, 2, "Goal acceptance is unknown")
            if handle.accepted:
                reply = self.wait_result(handle.cancel_goal_async(), 2, "Cancel timed out")
                if not reply.goals_canceling:
                    raise RuntimeError("Controller did not confirm cancellation")
                print("Controller accepted the cancellation request.")
        except (RuntimeError, KeyboardInterrupt) as error:
            self.get_logger().error(f"{error}. Check robot status locally.")

    def run(self, degrees, move_seconds, hold_seconds):
        if not self.client.wait_for_server(timeout_sec=5):
            raise RuntimeError(f"Trajectory action unavailable: {ACTION}")
        start, start_positions = self.fresh_position()
        target = start + math.radians(degrees)
        print(
            f"{JOINT}: {math.degrees(start):+.2f} -> {math.degrees(target):+.2f} "
            f"-> {math.degrees(start):+.2f} deg ({move_seconds}s per leg, "
            f"{hold_seconds:g}s hold at target)", flush=True
        )
        target_positions = list(start_positions)
        target_positions[JOINTS.index(JOINT)] = target
        self.move(target_positions, move_seconds)
        if hold_seconds:
            self.dwell(hold_seconds)
        self.move(start_positions, move_seconds)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--degrees", type=float, default=45.0, help="Signed offset (default: +45)")
    parser.add_argument("--dwell", type=float, default=0.0, help="Seconds to hold at the target")
    parser.add_argument(
        "--move-seconds", type=int, default=MOVE_SECONDS,
        help=f"Seconds per movement leg (default: {MOVE_SECONDS})",
    )
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = WristTest()
    try:
        node.run(args.degrees, args.move_seconds, args.dwell)
        return 0
    except KeyboardInterrupt:
        node.cancel_pending()
        return 130
    except (RuntimeError, ValueError, KeyError) as error:
        node.get_logger().error(str(error))
        node.cancel_pending()
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
