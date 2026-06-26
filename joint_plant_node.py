#!/usr/bin/env python3
"""Zero-delay JointState plant: mirror joint_commands to joint_states."""

import math
from typing import Dict, List

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


def _is_finite(value: float) -> bool:
    return not (math.isnan(value) or math.isinf(value))


class JointPlantNode(Node):
    def __init__(self) -> None:
        super().__init__('swerve_joint_plant')

        self.declare_parameter('command_topic', '/sim/joint_commands')
        self.declare_parameter('state_topic', '/sim/joint_states')
        self.declare_parameter('publish_rate_hz', 100.0)
        self.declare_parameter('steering_joints', ['steel1', 'steel2', 'steel3', 'steel4'])
        self.declare_parameter('drive_joints', ['wheel1', 'wheel2', 'wheel3', 'wheel4'])
        self.declare_parameter('initial_steering_deg', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('initial_drive_rpm', [0.0, 0.0, 0.0, 0.0])

        command_topic = self.get_parameter('command_topic').value
        state_topic = self.get_parameter('state_topic').value
        rate_hz = float(self.get_parameter('publish_rate_hz').value)

        steering_joints: List[str] = list(self.get_parameter('steering_joints').value)
        drive_joints: List[str] = list(self.get_parameter('drive_joints').value)
        self.joint_names = steering_joints + drive_joints

        init_steer = list(self.get_parameter('initial_steering_deg').value)
        init_drive = list(self.get_parameter('initial_drive_rpm').value)
        n = len(steering_joints)
        self.steer_deg = [float(init_steer[i]) for i in range(n)]
        self.drive_rpm = [float(init_drive[i]) for i in range(n)]
        self.name_to_index: Dict[str, int] = {
            name: idx for idx, name in enumerate(self.joint_names)
        }

        self.state_pub = self.create_publisher(JointState, state_topic, 10)
        self.create_subscription(JointState, command_topic, self._on_command, 10)
        self.create_timer(1.0 / max(rate_hz, 1.0), self._publish_state)

        self.get_logger().info(
            f'Joint plant echo: {command_topic} -> {state_topic} @ {rate_hz:.1f} Hz'
        )

    def _on_command(self, msg: JointState) -> None:
        for idx, name in enumerate(msg.name):
            joint_idx = self.name_to_index.get(name)
            if joint_idx is None:
                continue

            pos = msg.position[idx] if idx < len(msg.position) else float('nan')
            vel = msg.velocity[idx] if idx < len(msg.velocity) else float('nan')

            if joint_idx < 4:
                if _is_finite(pos):
                    self.steer_deg[joint_idx] = pos
            else:
                drive_idx = joint_idx - 4
                if _is_finite(vel):
                    self.drive_rpm[drive_idx] = vel

    def _publish_state(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_names)
        msg.position = self.steer_deg + [0.0, 0.0, 0.0, 0.0]
        msg.velocity = [0.0, 0.0, 0.0, 0.0] + self.drive_rpm
        self.state_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JointPlantNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
