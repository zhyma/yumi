#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState


class JointStateAggregator(Node):
    def __init__(self):
        super().__init__("yumi_joint_state_publisher")
        self._states = {}
        self._publisher = self.create_publisher(JointState, "/joint_states", 10)
        self.create_subscription(
            JointState, "/yumi/joint_states", self._arm_state, 10
        )
        self.create_subscription(
            JointState, "/yumi/gripper_states", self._gripper_state, 10
        )

    def _arm_state(self, message):
        self._states["arm"] = message
        self._publish()

    def _gripper_state(self, message):
        self._states["gripper"] = message
        self._publish()

    def _publish(self):
        messages = [
            self._states[key] for key in ("arm", "gripper") if key in self._states
        ]
        if not messages:
            return

        output = JointState()
        output.header.stamp = self.get_clock().now().to_msg()
        for message in messages:
            output.name.extend(message.name)
            output.position.extend(message.position)

        if all(len(message.velocity) == len(message.name) for message in messages):
            for message in messages:
                output.velocity.extend(message.velocity)
        if all(len(message.effort) == len(message.name) for message in messages):
            for message in messages:
                output.effort.extend(message.effort)
        self._publisher.publish(output)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = JointStateAggregator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
