# System Design Overview

This document dives deeper into how the project satisfies the requirements of:
1. Converting a 3D map into a 2D map suitable for navigation
2. Planning a path on that 2D map
3. Tracking the planned trajectory via Stanley control, verified both in software and Gazebo simulation

## 3D → 2D Projection

- **Inputs**: `/map_cloud` (`sensor_msgs/PointCloud2`)
- **Process**:
  - Filter points by height (configurable `z_min`/`z_max`).
  - Project surviving XYZ points into discrete cells of an `OccupancyGrid` defined by `GridSpecs` (resolution, width/height, origin).
  - Apply hit accumulation plus thresholding to mark cells as occupied (`>50` → occupied in ROS semantics).
- **Outputs**: `/projected_map` ready for 2D planning.

This keeps the computation deterministic and light-weight, so it can run online while a LiDAR/Ouster/Depth camera populates the map.

## Path Planning Layer

- **Inputs**: `/projected_map`, `/start_pose`, `/goal_pose`
- **Algorithm**: Standard grid-based A* with 8-connected neighborhood. Costs are Euclidean (1, √2) ensuring smooth diagonals. Planner checks bounds and collision before searching.
- **Outputs**: `/planned_path` (`nav_msgs/Path`) in world coordinates after converting grid indices back to metric space.
- **Replanning**: Timer-driven (`plan_rate_hz`), so new start/goal or updated maps result in automatic replans.

## Stanley Tracking Layer

- **Inputs**: `/planned_path`, `/odom`
- **Implementation details**:
  - Finds the closest waypoint, computes heading error and cross-track error.
  - Applies Stanley equation (with `gain`, `softening`) and caps steer angle.
  - Converts steer to angular velocity via wheelbase; publishes `geometry_msgs/Twist` for differential-drive robots.
- **Outputs**: `/cmd_vel` consumed by Gazebo diff-drive plugin or a physical robot.

## Testing Strategy

- Unit tests inside `tests/test_utils.py` cover: projection, A* correctness, and basic Stanley behavior.
- `pipeline.launch.py` is suitable for bag-file/replay testing.
- `gazebo_pipeline.launch.py` adds Gazebo world + robot to close the loop in simulation.

## Gazebo Environment

- **World**: `gazebo/worlds/flat_track.world` with a ground plane and a simple obstacle wall to exercise the planner.
- **Robot**: `gazebo/models/stanley_bot` (diff-drive, Gazebo ROS plugin). URDF copy used for TF/visualization.
- **Workflow**:
  1. Gazebo publishes `/odom` via the diff-drive plugin.
  2. Pipeline nodes run exactly as they would on hardware.
  3. Demo goal publisher seeds start/goal; you can replace with teleop or RViz 2.

## Extensibility Notes

- Swap `AStarPlanner` for Hybrid-A*/RRT* by updating `map_plan_stanley/utils.py` and `a_star_planner_node.py`.
- Replace projection with PCL-based ray casting for more accuracy.
- Integrate Nav2 costmaps for dynamic obstacle handling—the node APIs already match standard ROS messages.
