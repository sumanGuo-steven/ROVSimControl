#!/usr/bin/env python3
"""
Bridge simulated ROV motion to turtlesim.

Subscribes:
  - /sim_dvl (custom_msgs/DvlData): body-frame velocities
  - /sim_imu (custom_msgs/ImuData): angular velocity
Publishes:
  - /turtle1/cmd_vel (geometry_msgs/Twist): turtlesim velocity command

Mapping (minimal):
  - Twist.linear.x  = DVL.velocity_x
  - Twist.angular.z = IMU.angular_velocity

This lets you visualize the closed-loop ROV simulation using turtlesim.
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from custom_msgs.msg import DvlData, ImuData


class TurtlesimCmdVelBridgeNode(Node):
    """Convert simulated sensor outputs into turtlesim cmd_vel."""

    DT = 0.02  # 50 Hz publish rate to match the sim/control loop

    def __init__(self) -> None:
        super().__init__('turtlesim_cmd_vel_bridge')

        self._body_vx = 0.0
        self._omega = 0.0

        self.create_subscription(DvlData, '/sim_dvl', self._on_dvl, 10)
        self.create_subscription(ImuData, '/sim_imu', self._on_imu, 10)

        self._cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self._timer = self.create_timer(self.DT, self._publish_cmd)

        self.get_logger().info(
            'turtlesim_cmd_vel_bridge 已启动 —— /sim_dvl+/sim_imu → /turtle1/cmd_vel'
        )

    def _on_dvl(self, msg: DvlData) -> None:
        self._body_vx = float(msg.velocity_x)

    def _on_imu(self, msg: ImuData) -> None:
        self._omega = float(msg.angular_velocity)

    def _publish_cmd(self) -> None:
        cmd = Twist()
        cmd.linear.x = self._body_vx
        cmd.angular.z = self._omega
        self._cmd_pub.publish(cmd)

        self.get_logger().info(
            f'cmd_vel: v={cmd.linear.x:+.3f}, w={cmd.angular.z:+.3f}',
            throttle_duration_sec=1.0,
        )


def main(args: list[str] | None = None) -> None:
    """Node entrypoint."""
    rclpy.init(args=args)
    node = TurtlesimCmdVelBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('收到键盘中断，正在关闭 turtlesim_cmd_vel_bridge ...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
