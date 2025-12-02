# Map → Plan → Stanley (ROS 2)

This workspace contains a ROS 2 (Humble) package that demonstrates the complete pipeline requested:

1. Convert an incoming 3D point cloud map to a 2D occupancy grid.
2. Run A* path planning on the 2D grid between configurable start/goal poses.
3. Track the planned path with a Stanley controller that publishes velocity commands for a differential-drive robot.
4. Validate everything inside Gazebo with a minimalist robot, ground obstacles, and demo goal publisher.

## Repository Layout

```
ros2_ws/
  src/map_plan_stanley/
    map_plan_stanley/        # Python nodes and reusable utilities
    config/                  # Shared ROS parameters
    launch/                  # Bring-up and Gazebo launch files
    gazebo/                  # World & robot model for simulation
    description/             # URDF used by robot_state_publisher
    tests/                   # Pytest-based verification of core logic
```

## Key Nodes

- `pointcloud_to_grid`: Projects `/map_cloud` (`PointCloud2`) into `/projected_map` (`OccupancyGrid`). Parameters cover resolution, bounds, and height filtering.
- `a_star_planner`: Consumes `/projected_map`, `/start_pose`, `/goal_pose` and publishes `/planned_path` (`nav_msgs/Path`).
- `stanley_tracker`: Tracks `/planned_path` using `/odom` feedback and outputs `/cmd_vel` via a Stanley algorithm.
- `publish_demo_goals`: Simple helper that publishes demo start/goal poses so the pipeline works out of the box.

## Build & Run

```bash
# Install ROS 2 Humble desktop + Gazebo dependencies beforehand.
source /opt/ros/humble/setup.bash
cd /workspace/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### Pure pipeline (no Gazebo)

```bash
ros2 launch map_plan_stanley pipeline.launch.py
```

Publish your own `/map_cloud` point cloud or remap from existing SLAM.

### Gazebo simulation with demo robot

```bash
ros2 launch map_plan_stanley gazebo_pipeline.launch.py
```

This launch file:

- boots Gazebo with a flat test world and a barrier obstacle,
- spawns the differential-drive `stanley_bot`,
- runs the three pipeline nodes plus the demo goal publisher,
- wires Gazebo odometry into the Stanley controller via the diff-drive plugin.

## Testing

Unit tests cover path projection, A* planner, and Stanley controller math:

```bash
colcon test --packages-select map_plan_stanley
colcon test-result --verbose
```

## Extending

- Swap the `publish_demo_goals` node with your own mission planner or interactive tools (e.g., RViz 2).
- Replace Gazebo world/model with detailed environments as needed.
- Tune `config/params.yaml` for your sensors and vehicle geometry.
