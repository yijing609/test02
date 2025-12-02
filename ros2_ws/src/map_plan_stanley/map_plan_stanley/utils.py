from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class GridSpecs:
    """Geometry helper for 2D occupancy grids."""

    resolution: float
    width: int
    height: int
    origin_x: float
    origin_y: float

    @property
    def size(self) -> Tuple[int, int]:
        return self.width, self.height


def world_to_grid(x: float, y: float, specs: GridSpecs) -> Optional[Tuple[int, int]]:
    gx = int((x - specs.origin_x) / specs.resolution)
    gy = int((y - specs.origin_y) / specs.resolution)
    if 0 <= gx < specs.width and 0 <= gy < specs.height:
        return gx, gy
    return None


def grid_to_world(gx: int, gy: int, specs: GridSpecs) -> Tuple[float, float]:
    wx = specs.origin_x + (gx + 0.5) * specs.resolution
    wy = specs.origin_y + (gy + 0.5) * specs.resolution
    return wx, wy


def project_points_to_grid(
    points: np.ndarray,
    specs: GridSpecs,
    z_min: float,
    z_max: float,
    occupancy_threshold: int = 1,
) -> np.ndarray:
    """Project 3D points onto a 2D grid."""

    grid = np.zeros((specs.height, specs.width), dtype=np.int32)
    if points.size == 0:
        return grid

    mask = (points[:, 2] >= z_min) & (points[:, 2] <= z_max)
    filtered = points[mask]
    for px, py, _ in filtered:
        idx = world_to_grid(px, py, specs)
        if idx:
            gx, gy = idx
            grid[gy, gx] = min(grid[gy, gx] + 1, 255)

    occupied = (grid >= occupancy_threshold).astype(np.int8)
    return occupied


class AStarPlanner:
    def __init__(self, obstacle_grid: np.ndarray):
        self.occ = obstacle_grid
        self.height, self.width = obstacle_grid.shape
        self.move_set = [
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)),
            (-1, 1, math.sqrt(2)),
            (-1, -1, math.sqrt(2)),
        ]

    def in_bounds(self, node: Tuple[int, int]) -> bool:
        gx, gy = node
        return 0 <= gx < self.width and 0 <= gy < self.height

    def obstacle_free(self, node: Tuple[int, int]) -> bool:
        gx, gy = node
        return self.occ[gy, gx] == 0

    def heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def reconstruct_path(
        self,
        came_from: dict,
        current: Tuple[int, int],
    ) -> List[Tuple[int, int]]:
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path

    def plan(
        self,
        start: Tuple[int, int],
        goal: Tuple[int, int],
    ) -> Optional[List[Tuple[int, int]]]:
        if not (self.in_bounds(start) and self.in_bounds(goal)):
            return None
        if not (self.obstacle_free(start) and self.obstacle_free(goal)):
            return None

        open_set: List[Tuple[float, Tuple[int, int]]] = []
        import heapq

        heapq.heappush(open_set, (0.0, start))
        came_from: dict = {}
        g_score = {start: 0.0}

        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal:
                return self.reconstruct_path(came_from, current)

            for dx, dy, step_cost in self.move_set:
                neighbor = (current[0] + dx, current[1] + dy)
                if not (self.in_bounds(neighbor) and self.obstacle_free(neighbor)):
                    continue
                tentative_g = g_score[current] + step_cost
                if tentative_g < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_score, neighbor))
        return None


def path_to_world(
    path: Sequence[Tuple[int, int]],
    specs: GridSpecs,
) -> List[Tuple[float, float]]:
    return [grid_to_world(x, y, specs) for x, y in path]


class StanleyController:
    def __init__(
        self,
        *,
        wheelbase: float,
        gain: float,
        softening: float,
        target_speed: float,
        max_steer: float,
    ):
        self.wheelbase = max(wheelbase, 0.01)
        self.gain = gain
        self.softening = softening
        self.target_speed = target_speed
        self.max_steer = max_steer

    def nearest_point(
        self,
        pose_xy: Tuple[float, float],
        path: Sequence[Tuple[float, float]],
    ) -> Tuple[int, Tuple[float, float]]:
        distances = [math.hypot(pose_xy[0] - px, pose_xy[1] - py) for px, py in path]
        idx = int(np.argmin(distances)) if distances else 0
        return idx, path[idx]

    def compute_control(
        self,
        pose_xy: Tuple[float, float],
        yaw: float,
        current_speed: float,
        path: Sequence[Tuple[float, float]],
    ) -> Tuple[float, float]:
        if not path:
            return 0.0, 0.0

        idx, target = self.nearest_point(pose_xy, path)
        heading_path = yaw
        if idx < len(path) - 1:
            next_pt = path[idx + 1]
            heading_path = math.atan2(next_pt[1] - target[1], next_pt[0] - target[0])

        heading_error = normalize_angle(heading_path - yaw)
        crosstrack_error = (pose_xy[0] - target[0]) * math.sin(heading_path) - (
            pose_xy[1] - target[1]
        ) * math.cos(heading_path)

        velocity = self.target_speed if current_speed == 0.0 else current_speed
        stanley_term = math.atan2(self.gain * crosstrack_error, self.softening + velocity)
        steer = heading_error + stanley_term
        steer = max(min(steer, self.max_steer), -self.max_steer)
        omega = velocity / self.wheelbase * math.tan(steer)

        return self.target_speed, omega


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))
