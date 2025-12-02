from __future__ import annotations

from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node

from .utils import AStarPlanner, GridSpecs, path_to_world, world_to_grid


class AStarPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__('a_star_planner')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('plan_rate_hz', 1.0)

        self.frame_id: str = self.get_parameter('frame_id').value
        plan_period = 1.0 / max(self.get_parameter('plan_rate_hz').value, 0.1)

        self.grid_specs: Optional[GridSpecs] = None
        self.occupancy: Optional[np.ndarray] = None
        self.start_pose: Optional[PoseStamped] = None
        self.goal_pose: Optional[PoseStamped] = None
        self.latest_path: Optional[Path] = None

        self.map_sub = self.create_subscription(
            OccupancyGrid, '/projected_map', self.map_callback, 5
        )
        self.start_sub = self.create_subscription(
            PoseStamped, '/start_pose', self.start_callback, 5
        )
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 5
        )
        self.path_pub = self.create_publisher(Path, '/planned_path', 5)

        self.timer = self.create_timer(plan_period, self.plan_once)
        self.get_logger().info('Initialized A* planner node.')

    def map_callback(self, msg: OccupancyGrid) -> None:
        self.grid_specs = GridSpecs(
            resolution=msg.info.resolution,
            width=msg.info.width,
            height=msg.info.height,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
        )
        data = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        self.occupancy = (data > 50).astype(np.int8)

    def start_callback(self, msg: PoseStamped) -> None:
        self.start_pose = msg

    def goal_callback(self, msg: PoseStamped) -> None:
        self.goal_pose = msg

    def plan_once(self) -> None:
        if not (self.occupancy is not None and self.grid_specs):
            return
        if not (self.start_pose and self.goal_pose):
            return

        start = world_to_grid(
            self.start_pose.pose.position.x,
            self.start_pose.pose.position.y,
            self.grid_specs,
        )
        goal = world_to_grid(
            self.goal_pose.pose.position.x,
            self.goal_pose.pose.position.y,
            self.grid_specs,
        )
        if start is None or goal is None:
            self.get_logger().warn('Start or goal is out of bounds.')
            return

        planner = AStarPlanner(self.occupancy)
        grid_path = planner.plan(start, goal)
        if grid_path is None:
            self.get_logger().warn('Failed to find a path with A*.')
            return

        world_path = path_to_world(grid_path, self.grid_specs)
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.frame_id

        for wx, wy in world_path:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        self.latest_path = path_msg
        self.path_pub.publish(path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = AStarPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
