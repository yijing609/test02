from __future__ import annotations

import math
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


class DemoGoalPublisher(Node):
    def __init__(self) -> None:
        super().__init__('demo_goal_publisher')
        self.declare_parameter('start', [0.0, 0.0, 0.0])
        self.declare_parameter('goal', [10.0, 5.0, math.pi / 4])
        self.frame_id = 'map'

        self.start_pub = self.create_publisher(PoseStamped, '/start_pose', 1)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 1)
        self.timer = self.create_timer(2.0, self.publish_once)
        self.published = False

    def publish_once(self) -> None:
        if self.published:
            return
        start = self.get_parameter('start').value
        goal = self.get_parameter('goal').value

        start_msg = PoseStamped()
        start_msg.header.frame_id = self.frame_id
        start_msg.pose.position.x = float(start[0])
        start_msg.pose.position.y = float(start[1])
        start_msg.pose.orientation.w = 1.0

        goal_msg = PoseStamped()
        goal_msg.header.frame_id = self.frame_id
        goal_msg.pose.position.x = float(goal[0])
        goal_msg.pose.position.y = float(goal[1])
        goal_msg.pose.orientation.z = math.sin(float(goal[2]) / 2.0)
        goal_msg.pose.orientation.w = math.cos(float(goal[2]) / 2.0)

        self.start_pub.publish(start_msg)
        self.goal_pub.publish(goal_msg)
        self.get_logger().info('Published demo start/goal.')
        self.published = True


def main(args=None):
    rclpy.init(args=args)
    node = DemoGoalPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
