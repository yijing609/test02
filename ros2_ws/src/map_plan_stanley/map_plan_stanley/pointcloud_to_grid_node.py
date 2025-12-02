from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import OccupancyGrid

from .utils import GridSpecs, project_points_to_grid


class PointCloudToGrid(Node):
    def __init__(self) -> None:
        super().__init__('pointcloud_to_grid')
        self.declare_parameter('resolution', 0.2)
        self.declare_parameter('width', 200)
        self.declare_parameter('height', 200)
        self.declare_parameter('origin_x', -20.0)
        self.declare_parameter('origin_y', -20.0)
        self.declare_parameter('z_min', -0.2)
        self.declare_parameter('z_max', 1.5)
        self.declare_parameter('occupancy_threshold', 2)
        self.declare_parameter('frame_id', 'map')

        self.specs = GridSpecs(
            resolution=self.get_parameter('resolution').value,
            width=self.get_parameter('width').value,
            height=self.get_parameter('height').value,
            origin_x=self.get_parameter('origin_x').value,
            origin_y=self.get_parameter('origin_y').value,
        )
        self.z_min = self.get_parameter('z_min').value
        self.z_max = self.get_parameter('z_max').value
        self.occupancy_threshold = self.get_parameter('occupancy_threshold').value
        self.frame_id = self.get_parameter('frame_id').value

        self.subscription = self.create_subscription(
            PointCloud2,
            '/map_cloud',
            self.cloud_callback,
            5,
        )
        self.publisher = self.create_publisher(OccupancyGrid, '/projected_map', 5)
        self.get_logger().info('Initialized PointCloudToGrid node.')

    def cloud_callback(self, msg: PointCloud2) -> None:
        points = np.array(list(point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)))
        grid = project_points_to_grid(points, self.specs, self.z_min, self.z_max, self.occupancy_threshold)
        grid_msg = OccupancyGrid()
        grid_msg.header.stamp = self.get_clock().now().to_msg()
        grid_msg.header.frame_id = self.frame_id
        grid_msg.info.resolution = self.specs.resolution
        grid_msg.info.width = self.specs.width
        grid_msg.info.height = self.specs.height
        grid_msg.info.origin.position.x = self.specs.origin_x
        grid_msg.info.origin.position.y = self.specs.origin_y
        grid_msg.data = (grid.flatten(order='C') * 100).tolist()
        self.publisher.publish(grid_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudToGrid()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
