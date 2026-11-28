#!/usr/bin/env python3
"""Run a relative move and return on the YuMi right wrist (axis 6)."""

import argparse
import math
import time
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint


JOINT = "yumi_joint_6_r"
ACTION = "/yumi/joint_traj_pos_controller_both/follow_joint_trajectory"
MOVE_SECONDS = 8
MIN_MOVE_SECONDS = 2
GOAL_TOLERANCE = math.radians(1)


class WristTest(Node):
    def __init__(self):
        super().__init__("yumi_right_wrist_test")
        self.position = None
        self.position_received_at = 0.0
        self.description = None
        self.pending_goal = None
        self.client = ActionClient(self, FollowJointTrajectory, ACTION)
        self.create_subscription(
            JointState, "/joint_states", self.on_state, qos_profile_sensor_data
        )
        self.create_subscription(
            String, "/yumi/robot_description", self.on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def on_state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        value = positions.get(JOINT, math.nan)
        self.position = value if msg.name.count(JOINT) == 1 and math.isfinite(value) else None
        self.position_received_at = time.monotonic()

    def on_description(self, msg):
        self.description = msg.data

    def wait_until(self, condition, message):
        deadline = time.monotonic() + 5
        while not condition():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError(message)
            rclpy.spin_once(self, timeout_sec=min(remaining, 0.1))

    def fresh_position(self):
        self.position = None
        self.wait_until(lambda: self.position is not None, f"No valid feedback for {JOINT}")
        return self.position

    def wait_result(self, future, timeout, message):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(message)
        return future.result()

    def move(self, target, seconds=MOVE_SECONDS):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [JOINT]
        point = JointTrajectoryPoint(
            positions=[target], velocities=[0.0], time_from_start=Duration(sec=seconds)
        )
        goal.trajectory.points = [point]
        goal.path_tolerance = [JointTolerance(name=JOINT, position=math.radians(5))]
        goal.goal_tolerance = [JointTolerance(name=JOINT, position=GOAL_TOLERANCE)]
        goal.goal_time_tolerance = Duration(sec=3)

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
        actual = self.fresh_position()
        if abs(actual - target) > GOAL_TOLERANCE:
            raise RuntimeError(f"Feedback after the move was {math.degrees(actual):.2f} deg")
        print(f"Reached {math.degrees(actual):+.2f} deg", flush=True)

    def dwell(self, target, seconds):
        start = time.monotonic()
        deadline = start + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=min(max(0.0, deadline - time.monotonic()), 0.1))
            if self.position is None or time.monotonic() - self.position_received_at > 0.25:
                raise RuntimeError("Lost wrist feedback during the hold")
            if abs(self.position - target) > GOAL_TOLERANCE:
                raise RuntimeError("Wrist left the target tolerance during the hold")
        print(f"Held target for {time.monotonic() - start:.3f} s", flush=True)

    def round_trip_without_tolerances(self, start, target, move_seconds, hold_seconds):
        """Send the complete timed round trip as one goal without feedback tolerances."""
        def duration(seconds):
            nanoseconds = round(seconds * 1e9)
            return Duration(sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [JOINT]
        goal.trajectory.points = [
            JointTrajectoryPoint(
                positions=[target], velocities=[0.0], time_from_start=duration(move_seconds)
            ),
            JointTrajectoryPoint(
                positions=[target], velocities=[0.0],
                time_from_start=duration(move_seconds + hold_seconds),
            ),
            JointTrajectoryPoint(
                positions=[start], velocities=[0.0],
                time_from_start=duration(2 * move_seconds + hold_seconds),
            ),
        ]
        # -1 erases the default tolerance for this goal. The controller still
        # enforces the trajectory timing and the hardware interface clamps URDF limits.
        goal.path_tolerance = [JointTolerance(name=JOINT, position=-1.0)]
        goal.goal_tolerance = [JointTolerance(name=JOINT, position=-1.0)]
        goal.goal_time_tolerance = Duration(sec=1)

        self.pending_goal = self.client.send_goal_async(goal)
        handle = self.wait_result(self.pending_goal, 3, "No response to the trajectory goal")
        if not handle.accepted:
            self.pending_goal = None
            raise RuntimeError("The trajectory controller rejected the goal")
        result = self.wait_result(
            handle.get_result_async(), 2 * move_seconds + hold_seconds + 5,
            "Round-trip trajectory result timed out",
        )
        self.pending_goal = None
        if (
            result.status != GoalStatus.STATUS_SUCCEEDED
            or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL
        ):
            raise RuntimeError(
                f"Round trip failed (status {result.status}, code {result.result.error_code}): "
                f"{result.result.error_string}"
            )
        settle_deadline = time.monotonic() + 5.0
        while time.monotonic() < settle_deadline:
            actual = self.fresh_position()
            if abs(actual - start) <= GOAL_TOLERANCE:
                break
        print(f"Round trip complete; feedback {math.degrees(actual):+.2f} deg", flush=True)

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

    def run(self, degrees, move_seconds, hold_seconds, ignore_tolerances, execute):
        self.wait_until(lambda: self.description is not None, "No YuMi robot description")
        if execute and not self.client.wait_for_server(timeout_sec=5):
            raise RuntimeError(f"Trajectory action unavailable: {ACTION}")
        limit = ET.fromstring(self.description).find(f"./joint[@name='{JOINT}']/limit")
        if limit is None:
            raise RuntimeError(f"Joint limits unavailable for {JOINT}")
        lower, upper = float(limit.attrib["lower"]), float(limit.attrib["upper"])
        start = self.fresh_position()
        target = start + math.radians(degrees)
        if not (lower <= start <= upper and lower <= target <= upper):
            raise RuntimeError(f"Start or target for {JOINT} is outside the URDF limits")
        print(
            f"{JOINT}: {math.degrees(start):+.2f} -> {math.degrees(target):+.2f} "
            f"-> {math.degrees(start):+.2f} deg ({move_seconds}s per leg, "
            f"{hold_seconds:g}s hold at target)", flush=True
        )
        if execute:
            if ignore_tolerances:
                self.round_trip_without_tolerances(start, target, move_seconds, hold_seconds)
            else:
                self.move(target, move_seconds)
                if hold_seconds:
                    self.dwell(target, hold_seconds)
                self.move(start, move_seconds)
        else:
            print("Preview only. Pass --execute to send trajectory goals.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--degrees", type=float, default=45.0, help="Signed offset (default: +45)")
    parser.add_argument("--dwell", type=float, default=0.0, help="Seconds to hold at the target")
    parser.add_argument(
        "--move-seconds", type=int, default=MOVE_SECONDS,
        help=f"Seconds per movement leg (minimum: {MIN_MOVE_SECONDS}, default: {MOVE_SECONDS})",
    )
    parser.add_argument(
        "--ignore-tolerances", action="store_true",
        help="Disable path/goal tolerance aborts and send the timed round trip as one goal",
    )
    parser.add_argument("--execute", action="store_true", help="Send both trajectory goals")
    args = parser.parse_args()
    if not 0 < abs(args.degrees) <= 45:
        parser.error("--degrees must be nonzero and within [-45, 45]")
    if not math.isfinite(args.dwell) or args.dwell < 0:
        parser.error("--dwell must be a finite nonnegative duration")
    if args.move_seconds < MIN_MOVE_SECONDS:
        parser.error(f"--move-seconds must be at least {MIN_MOVE_SECONDS}")

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = WristTest()
    try:
        node.run(
            args.degrees, args.move_seconds, args.dwell, args.ignore_tolerances, args.execute
        )
        return 0
    except KeyboardInterrupt:
        node.cancel_pending()
        return 130
    except (RuntimeError, ET.ParseError, ValueError, KeyError) as error:
        node.get_logger().error(str(error))
        node.cancel_pending()
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
