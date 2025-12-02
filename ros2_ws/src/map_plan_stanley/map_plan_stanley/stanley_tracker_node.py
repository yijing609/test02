from __future__ import annotations

from typing import List, Sequence, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from tf_transformations import euler_from_quaternion

from .utils import StanleyController


class StanleyTracker(Node):
    def __init__(self) -> None:
        super().__init__('stanley_tracker')
        self.declare_parameter('wheelbase', 0.8)
        self.declare_parameter('gain', 1.5)
        self.declare_parameter('softening', 1.0)
        self.declare_parameter('target_speed', 0.8)
        self.declare_parameter('max_steer', 0.785)

        self.controller = StanleyController(
            wheelbase=float(self.get_parameter('wheelbase').value),
            gain=float(self.get_parameter('gain').value),
            softening=float(self.get_parameter('softening').value),
            target_speed=float(self.get_parameter('target_speed').value),
            max_steer=float(self.get_parameter('max_steer').value),
        )

        self.path_points: Sequence[Tuple[float, float]] = []
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_sub = self.create_subscription(Path, '/planned_path', self.path_callback, 5)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.get_logger().info('Stanley tracker ready.')

    def path_callback(self, msg: Path) -> None:
        self.path_points = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]

    def odom_callback(self, msg: Odometry) -> None:
        if not self.path_points:
            return
        pose = msg.pose.pose
        pose_xy = (pose.position.x, pose.position.y)
        quat = (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        roll, pitch, yaw = euler_from_quaternion(quat)
        twist = msg.twist.twist
        current_speed = (twist.linear.x**2 + twist.linear.y**2) ** 0.5
        linear, angular = self.controller.compute_control(pose_xy, yaw, current_speed, self.path_points)
        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = StanleyTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
