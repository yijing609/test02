import math

import numpy as np

from map_plan_stanley.utils import (
    AStarPlanner,
    GridSpecs,
    StanleyController,
    project_points_to_grid,
    world_to_grid,
)


def test_project_points_creates_obstacles():
    specs = GridSpecs(0.5, 10, 10, -2.5, -2.5)
    points = np.array([
        [0.0, 0.0, 0.1],
        [0.0, 0.0, 0.2],
        [1.0, 1.0, 0.3],
    ])
    grid = project_points_to_grid(points, specs, -1.0, 1.0, occupancy_threshold=1)
    idx = world_to_grid(0.0, 0.0, specs)
    assert idx is not None
    gx, gy = idx
    assert grid[gy, gx] == 1


def test_a_star_plans_diagonal():
    occ = np.zeros((10, 10), dtype=np.int8)
    planner = AStarPlanner(occ)
    path = planner.plan((0, 0), (9, 9))
    assert path is not None
    assert path[0] == (0, 0)
    assert path[-1] == (9, 9)


def test_stanley_tracks_straight_line():
    controller = StanleyController(
        wheelbase=1.0,
        gain=1.0,
        softening=0.1,
        target_speed=1.0,
        max_steer=0.5,
    )
    path = [(i * 0.5, 0.0) for i in range(10)]
    linear, angular = controller.compute_control((0.1, 0.2), 0.0, 0.0, path)
    assert math.isclose(linear, 1.0, rel_tol=1e-5)
    assert abs(angular) < 2.0
