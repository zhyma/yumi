#!/usr/bin/env python3
"""Read-only precondition for a single velocity-controller spawn. No retries."""
import math
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

NAMES = tuple(f'yumi_joint_{j}_{arm}' for arm in 'lr' for j in range(1, 8))
WINDOW = 500_000_000
GAP = 20_000_000
STARTUP_RANGE_DEG = 0.1


class Quiet:
    def __init__(self, threshold=STARTUP_RANGE_DEG):
        self.range_rad = math.radians(threshold)
        self.last = self.last_stamp = 0
        self.start = None

    def update(self, msg, now, wall):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if (len(msg.name) != 14 or len(msg.position) != 14 or set(msg.name) != set(NAMES)
                or not all(map(math.isfinite, msg.position)) or abs(stamp - wall) > GAP
                or stamp <= self.last_stamp):
            self.start = None
            return False
        q = dict(zip(msg.name, msg.position))
        if now - self.last > GAP or stamp - self.last_stamp > GAP:
            self.start = None
        self.last, self.last_stamp = now, stamp
        if self.start is not None:
            for name, value in q.items():
                self.lo[name] = min(value, self.lo[name])
                self.hi[name] = max(value, self.hi[name])
                if self.hi[name] - self.lo[name] >= self.range_rad:
                    self.start = None
                    break
        if self.start is None:
            self.start, self.first_stamp = now, stamp
            self.lo, self.hi = q.copy(), q.copy()
        return now - self.start >= WINDOW and stamp - self.first_stamp >= WINDOW


def main():
    rclpy.init()
    node = rclpy.create_node('yumi_wait_for_feedback')
    value = node.declare_parameter('startup_range_deg', STARTUP_RANGE_DEG).value
    if value not in (.03, STARTUP_RANGE_DEG):
        return 1
    window = Quiet(value)
    ready = False

    def receive(msg):
        nonlocal ready
        ready = window.update(msg, time.monotonic_ns(), time.time_ns())

    topic = '/yumi/joint_states'
    node.create_subscription(JointState, topic, receive,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    # 95 s initial hardware wait and 15 s startup allowance.
    deadline = time.monotonic() + 110.
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if node.count_publishers(topic) > 1:
                node.get_logger().error('Ambiguous joint feedback; velocity startup cancelled')
                return 1
            if ready and node.count_publishers(topic) == 1 and time.monotonic_ns()-window.last < GAP:
                node.get_logger().info('14 joints quiet for 500 ms; requesting one velocity handover')
                return 0
        node.get_logger().error('No stable 14-joint feedback; velocity startup cancelled')
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
