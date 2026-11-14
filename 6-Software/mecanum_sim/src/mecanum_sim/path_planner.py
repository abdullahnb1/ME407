"""2D REP-103 occupancy grid extraction from MuJoCo models and EDT + A* + spline path planner."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple, Union

import mujoco
import numpy as np
from scipy.interpolate import splprep, splev
from scipy.ndimage import distance_transform_edt

from mecanum_sim.config import ArenaConfig, RobotConfig
from mecanum_sim.trajectory import CubicSplineTrajectory, create_trajectory


# Static worldbody geoms that are physically traversable by the mecanum wheels
TRAVERSABLE_GEOM_NAMES = {
    "floor",
    "ramp_climb",
    "ramp_descent",
    "bridge_plateau",
    "banked_wedge",
}

TRAVERSABLE_GEOM_PREFIXES = (
    "door_threshold",
    "open_threshold",
    "cable_",
    "speed_hump",
    "rumble_",
)


def is_traversable_geom(name: Optional[str]) -> bool:
    """Returns True if a worldbody geom name represents a drivable surface or low-profile threshold."""
    if not name:
        return False
    low = name.strip().lower()
    if low in TRAVERSABLE_GEOM_NAMES:
        return True
    return low.startswith(TRAVERSABLE_GEOM_PREFIXES)


@dataclass
class PlanResult:
    """Container holding raw A* grid nodes, smoothed metric path, tangent headings, and trajectory waypoints."""

    grid_path: List[Tuple[int, int]]
    smooth_x: np.ndarray
    smooth_y: np.ndarray
    headings: np.ndarray
    waypoints: List[Dict[str, float]]
    success: bool = True
    message: str = "OK"

    @property
    def smoothed_points(self) -> np.ndarray:
        return np.column_stack([self.smooth_x, self.smooth_y])


class OccupancyGrid2D:
    """2D metric occupancy grid aligned with REP-103 world coordinates (+X East/Forward, +Y North/Left)."""

    def __init__(
        self,
        size_x: float = 8.0,
        size_y: float = 8.0,
        resolution: float = 0.05,
        grid: Optional[np.ndarray] = None,
    ):
        if resolution <= 0.0:
            raise ValueError(f"resolution must be positive, got {resolution}")
        self.size_x = float(size_x)
        self.size_y = float(size_y)
        self.resolution = float(resolution)

        self.x_min = -0.5 * self.size_x
        self.x_max = +0.5 * self.size_x
        self.y_min = -0.5 * self.size_y
        self.y_max = +0.5 * self.size_y

        self.cols = int(round(self.size_x / self.resolution))
        self.rows = int(round(self.size_y / self.resolution))

        if grid is not None:
            self.grid = np.asarray(grid, dtype=np.uint8).reshape(self.rows, self.cols)
        else:
            self.grid = np.zeros((self.rows, self.cols), dtype=np.uint8)

    @property
    def height(self) -> int:
        return self.rows

    @property
    def width(self) -> int:
        return self.cols

    @classmethod
    def from_mujoco_model(
        cls,
        model: mujoco.MjModel,
        arena_cfg: Optional[ArenaConfig] = None,
        resolution: float = 0.05,
    ) -> OccupancyGrid2D:
        """Rasterizes static impassable worldbody geoms from a compiled MjModel into a 2D occupancy grid."""
        sx = arena_cfg.size_x if arena_cfg is not None else 8.0
        sy = arena_cfg.size_y if arena_cfg is not None else 8.0
        occ = cls(size_x=sx, size_y=sy, resolution=resolution)

        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        xs = occ.x_min + (np.arange(occ.cols, dtype=float) + 0.5) * occ.resolution
        ys = occ.y_min + (np.arange(occ.rows, dtype=float) + 0.5) * occ.resolution
        X, Y = np.meshgrid(xs, ys)  # shape (rows, cols)
        half_res = 0.5 * occ.resolution

        for gid in range(model.ngeom):
            # Only consider static worldbody collision geoms (exclude robot geoms & visual-only geoms)
            if int(model.geom_bodyid[gid]) != 0:
                continue
            if int(model.geom_contype[gid]) == 0 and int(model.geom_conaffinity[gid]) == 0:
                continue
            if int(model.geom_group[gid]) == 1:
                continue

            g_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid)
            if is_traversable_geom(g_name):
                continue

            g_type = int(model.geom_type[gid])
            g_pos = data.geom_xpos[gid]
            g_mat = data.geom_xmat[gid].reshape(3, 3)
            g_size = model.geom_size[gid]

            if g_type == int(mujoco.mjtGeom.mjGEOM_PLANE):
                continue

            dx = X - float(g_pos[0])
            dy = Y - float(g_pos[1])

            if g_type == int(mujoco.mjtGeom.mjGEOM_CYLINDER) or g_type == int(mujoco.mjtGeom.mjGEOM_SPHERE):
                radius = max(float(g_size[0]), half_res)
                mask = (dx * dx + dy * dy) <= (radius * radius)
                occ.grid[mask] = 1

            elif g_type == int(mujoco.mjtGeom.mjGEOM_BOX):
                # Project world (dx, dy) onto box local X and Y axes
                lx = dx * float(g_mat[0, 0]) + dy * float(g_mat[1, 0])
                ly = dx * float(g_mat[0, 1]) + dy * float(g_mat[1, 1])
                hx = max(float(g_size[0]), half_res)
                hy = max(float(g_size[1]), half_res)
                mask = (np.abs(lx) <= hx) & (np.abs(ly) <= hy)
                occ.grid[mask] = 1

            elif g_type == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
                radius = max(float(g_size[0]), half_res)
                half_len = float(g_size[1])
                ax_x, ax_y = float(g_mat[0, 2]), float(g_mat[1, 2])
                proj = np.clip(dx * ax_x + dy * ax_y, -half_len, +half_len)
                dist_sq = (dx - proj * ax_x) ** 2 + (dy - proj * ax_y) ** 2
                occ.grid[dist_sq <= (radius * radius)] = 1

        return occ

    def world_to_grid(self, x: float, y: float, clip: bool = False) -> Tuple[int, int]:
        """Converts world (x, y) in meters to grid indices (row, col)."""
        col = int(math.floor((float(x) - self.x_min) / self.resolution))
        row = int(math.floor((float(y) - self.y_min) / self.resolution))
        if clip:
            row = max(0, min(self.rows - 1, row))
            col = max(0, min(self.cols - 1, col))
        return row, col

    def grid_to_world(self, row: int, col: int) -> Tuple[float, float]:
        """Converts grid cell (row, col) to world cell-center coordinates (x, y) in meters."""
        x = self.x_min + (float(col) + 0.5) * self.resolution
        y = self.y_min + (float(row) + 0.5) * self.resolution
        return x, y

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.rows and 0 <= col < self.cols

    def is_occupied_world(self, x: float, y: float) -> bool:
        row, col = self.world_to_grid(x, y, clip=False)
        if not self.in_bounds(row, col):
            return True
        return bool(self.grid[row, col] != 0)


class AStarPathPlanner:
    """Metric EDT costmap and 8-connected A* global planner with collision-validated spline smoothing."""

    def __init__(
        self,
        occupancy_grid: OccupancyGrid2D,
        robot_config: RobotConfig,
        safety_margin: float = 0.10,
        soft_cost_weight: float = 5.0,
        soft_cost_decay: float = 5.0,
    ):
        self.occ = occupancy_grid
        self.robot = robot_config
        self.safety_margin = float(safety_margin)
        self.soft_cost_weight = float(soft_cost_weight)
        self.soft_cost_decay = float(soft_cost_decay)

        # Inflation radius matches working/2_path_finding.py: max(width, length)/2 + safety_margin (0.10m)
        self.half_length = float(self.robot.chassis.length) / 2.0
        self.half_width = max(float(self.robot.chassis.width), float(self.robot.wheels.total_width)) / 2.0
        self.inscribed_radius = self.half_width
        self.circumradius = math.hypot(self.half_length, self.half_width)
        self.inflation_radius = max(self.half_width, self.half_length) + self.safety_margin

        # Vectorized Euclidean Distance Transform (in meters) and costmap
        self.distance_map_m, self.costmap = self._build_costmap()

    @property
    def cost_map(self) -> np.ndarray:
        return self.costmap

    def _build_costmap(self) -> Tuple[np.ndarray, np.ndarray]:
        """Computes vectorized metric distance field and exponential corridor-centering costmap."""
        dist_px = distance_transform_edt(1 - self.occ.grid)
        dist_m = dist_px * self.occ.resolution

        costmap = np.where(
            dist_m <= self.inflation_radius,
            np.inf,
            self.soft_cost_weight * np.exp(-self.soft_cost_decay * np.maximum(0.0, dist_m - self.inflation_radius)),
        )
        return dist_m, costmap

    def check_footprint_collision(self, x: float, y: float, theta: float = 0.0) -> bool:
        """Checks whether the robot's oriented 2D rectangular footprint collides with any occupied cell."""
        res = self.occ.resolution
        nx = max(3, int(math.ceil((2.0 * self.half_length) / res)) + 1)
        ny = max(3, int(math.ceil((2.0 * self.half_width) / res)) + 1)
        lx = np.linspace(-self.half_length, +self.half_length, nx)
        ly = np.linspace(-self.half_width, +self.half_width, ny)
        LX, LY = np.meshgrid(lx, ly)

        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        wx = float(x) + LX * cos_t - LY * sin_t
        wy = float(y) + LX * sin_t + LY * cos_t

        cols = np.floor((wx - self.occ.x_min) / res).astype(int)
        rows = np.floor((wy - self.occ.y_min) / res).astype(int)

        if np.any(rows < 0) or np.any(rows >= self.occ.rows) or np.any(cols < 0) or np.any(cols >= self.occ.cols):
            return True
        return bool(np.any(self.occ.grid[rows, cols] != 0))

    def _find_nearest_free_cell(self, row: int, col: int, max_search_radius_px: int = 20) -> Tuple[int, int]:
        """Finds the nearest non-infinite costmap cell if start/goal lies slightly inside an inflation margin."""
        row = max(0, min(self.occ.rows - 1, row))
        col = max(0, min(self.occ.cols - 1, col))
        if np.isfinite(self.costmap[row, col]):
            return row, col

        best_cell = (row, col)
        best_dist = float("inf")
        for dr in range(-max_search_radius_px, max_search_radius_px + 1):
            for dc in range(-max_search_radius_px, max_search_radius_px + 1):
                nr, nc = row + dr, col + dc
                if self.occ.in_bounds(nr, nc) and np.isfinite(self.costmap[nr, nc]):
                    d = dr * dr + dc * dc
                    if d < best_dist:
                        best_dist = d
                        best_cell = (nr, nc)
        if np.isfinite(best_dist):
            return best_cell
        raise ValueError(f"No collision-free cell found near grid ({row}, {col}).")

    def astar(
        self,
        start_rc: Tuple[int, int],
        goal_rc: Tuple[int, int],
    ) -> Optional[List[Tuple[int, int]]]:
        """8-connected metric A* search with closed-set pruning."""
        start = self._find_nearest_free_cell(*start_rc)
        goal = self._find_nearest_free_cell(*goal_rc)

        if start == goal:
            return [start]

        neighbors = [
            (0, 1, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (-1, 0, 1.0),
            (1, 1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)),
            (-1, -1, math.sqrt(2.0)),
        ]

        res = self.occ.resolution
        open_set: List[Tuple[float, Tuple[int, int]]] = []
        heapq.heappush(open_set, (0.0, start))
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        g_score: Dict[Tuple[int, int], float] = {start: 0.0}
        closed: set[Tuple[int, int]] = set()

        rows, cols = self.occ.rows, self.occ.cols
        costmap = self.costmap

        while open_set:
            _, current = heapq.heappop(open_set)
            if current in closed:
                continue
            if current == goal:
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                return path[::-1]

            closed.add(current)
            cur_g = g_score[current]
            cr, cc = current

            for dr, dc, step_mult in neighbors:
                nr, nc = cr + dr, cc + dc
                if not (0 <= nr < rows and 0 <= nc < cols):
                    continue
                neighbor = (nr, nc)
                if neighbor in closed:
                    continue
                cell_cost = float(costmap[nr, nc])
                if not math.isfinite(cell_cost):
                    continue

                # Prevent diagonal corner-cutting across adjacent blocked cells
                if dr != 0 and dc != 0:
                    if not (math.isfinite(costmap[cr + dr, cc]) and math.isfinite(costmap[cr, cc + dc])):
                        continue

                move_cost = res * step_mult * (1.0 + cell_cost)
                tentative_g = cur_g + move_cost

                if tentative_g < g_score.get(neighbor, float("inf")):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    h_score = math.hypot(goal[0] - nr, goal[1] - nc) * res
                    heapq.heappush(open_set, (tentative_g + h_score, neighbor))

        return None

    def _line_of_sight_free(self, p0: Tuple[float, float], p1: Tuple[float, float]) -> bool:
        """Checks whether the straight segment between world points p0 and p1 stays in finite costmap cells."""
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        steps = max(2, int(math.ceil(dist / (0.5 * self.occ.resolution))) + 1)
        for alpha in np.linspace(0.0, 1.0, steps):
            x = p0[0] + alpha * (p1[0] - p0[0])
            y = p0[1] + alpha * (p1[1] - p0[1])
            r, c = self.occ.world_to_grid(x, y, clip=False)
            if not self.occ.in_bounds(r, c) or not math.isfinite(self.costmap[r, c]):
                return False
        return True

    def _smooth_and_validate(
        self,
        world_pts: np.ndarray,
        num_samples: int = 200,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Applies B-spline smoothing (splprep/splev) with automatic collision-safe fallback."""
        n_pts = len(world_pts)
        if n_pts <= 2:
            xs = np.linspace(world_pts[0, 0], world_pts[-1, 0], num_samples)
            ys = np.linspace(world_pts[0, 1], world_pts[-1, 1], num_samples)
            return xs, ys

        # Try progressively tighter B-spline smoothing factors (in metric units)
        k_deg = min(3, n_pts - 1)
        base_s = max(0.005, 0.08 * n_pts * (self.occ.resolution ** 2))
        for s_scale in [1.0, 0.4, 0.1, 0.0]:
            try:
                tck, _ = splprep([world_pts[:, 0], world_pts[:, 1]], s=base_s * s_scale, k=k_deg)
                u_new = np.linspace(0.0, 1.0, num_samples)
                sx, sy = splev(u_new, tck)
                sx = np.asarray(sx, dtype=float)
                sy = np.asarray(sy, dtype=float)
                # Force exact endpoints
                sx[0], sy[0] = world_pts[0, 0], world_pts[0, 1]
                sx[-1], sy[-1] = world_pts[-1, 0], world_pts[-1, 1]

                # Validate that all smoothed points stay within finite costmap cells
                collision = False
                for x, y in zip(sx, sy):
                    r, c = self.occ.world_to_grid(float(x), float(y), clip=False)
                    if not self.occ.in_bounds(r, c) or not math.isfinite(self.costmap[r, c]):
                        collision = True
                        break
                if not collision:
                    return sx, sy
            except Exception:
                continue

        # Fallback: piecewise-linear interpolation along valid A* points
        diffs = np.diff(world_pts, axis=0)
        seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
        cum_s = np.insert(np.cumsum(seg_lens), 0, 0.0)
        if cum_s[-1] < 1e-6:
            return np.full(num_samples, world_pts[0, 0]), np.full(num_samples, world_pts[0, 1])
        s_query = np.linspace(0.0, cum_s[-1], num_samples)
        sx = np.interp(s_query, cum_s, world_pts[:, 0])
        sy = np.interp(s_query, cum_s, world_pts[:, 1])
        return sx, sy

    def plan(
        self,
        start_pose: Tuple[float, float, float],
        goal_pose: Union[Tuple[float, float], Tuple[float, float, float]],
        heading_mode: str = "holonomic",
        num_waypoints: int = 16,
    ) -> PlanResult:
        """Plans an obstacle-free path from start_pose to goal_pose and returns waypoints for CubicSplineTrajectory."""
        sx0, sy0, sth0 = float(start_pose[0]), float(start_pose[1]), float(start_pose[2])
        gx0, gy0 = float(goal_pose[0]), float(goal_pose[1])
        gth0 = float(goal_pose[2]) if len(goal_pose) >= 3 else sth0

        start_rc = self.occ.world_to_grid(sx0, sy0, clip=True)
        goal_rc = self.occ.world_to_grid(gx0, gy0, clip=True)

        grid_path = self.astar(start_rc, goal_rc)
        if grid_path is None or len(grid_path) == 0:
            raise ValueError(
                f"A* failed to find a valid path from ({sx0:.2f}, {sy0:.2f}) to ({gx0:.2f}, {gy0:.2f})."
            )

        # Convert grid path to world coordinates and anchor exact start/goal if collision-free
        world_pts = np.array([self.occ.grid_to_world(r, c) for r, c in grid_path], dtype=float)
        if math.isfinite(self.costmap[start_rc[0], start_rc[1]]):
            world_pts[0] = [sx0, sy0]
        if math.isfinite(self.costmap[goal_rc[0], goal_rc[1]]):
            world_pts[-1] = [gx0, gy0]

        smooth_x, smooth_y = self._smooth_and_validate(world_pts, num_samples=200)

        # Compute unwrapped tangent headings along smoothed path (matching working/path_finding.py)
        dx = np.gradient(smooth_x)
        dy = np.gradient(smooth_y)
        raw_headings = np.arctan2(dy, dx)
        headings = np.unwrap(raw_headings)

        # Subsample into clean waypoints for CubicSplineTrajectory
        n_wp = max(2, min(int(num_waypoints), len(smooth_x)))
        indices = np.linspace(0, len(smooth_x) - 1, n_wp).round().astype(int)
        indices = np.unique(indices)
        if len(indices) < 2:
            indices = np.array([0, len(smooth_x) - 1], dtype=int)

        waypoints: List[Dict[str, float]] = []
        dth_total = math.atan2(math.sin(gth0 - sth0), math.cos(gth0 - sth0))
        for k, idx in enumerate(indices):
            alpha = float(k) / float(len(indices) - 1)
            if heading_mode == "tangent":
                th = float(headings[idx])
                if k == 0:
                    th = sth0
                elif k == len(indices) - 1 and len(goal_pose) >= 3:
                    th = gth0
            else:
                # Holonomic mode: smoothly interpolate yaw from start_theta to goal_theta
                # Keeps narrow robot width aligned with X-axis doorways during transit
                th = sth0 + alpha * dth_total

            waypoints.append({
                "x": round(float(smooth_x[idx]), 4),
                "y": round(float(smooth_y[idx]), 4),
                "theta": round(float(th), 4),
            })

        return PlanResult(
            grid_path=grid_path,
            smooth_x=smooth_x,
            smooth_y=smooth_y,
            headings=headings,
            waypoints=waypoints,
        )

    def plan_trajectory(
        self,
        start_pose: Tuple[float, float, float],
        goal_pose: Union[Tuple[float, float], Tuple[float, float, float]],
        nominal_speed: Optional[float] = None,
        duration: Optional[float] = None,
        heading_mode: str = "holonomic",
    ) -> Tuple[CubicSplineTrajectory, PlanResult]:
        """Plans path and returns a ready-to-track CubicSplineTrajectory and PlanResult."""
        res = self.plan(start_pose, goal_pose, heading_mode=heading_mode)
        spd = nominal_speed or self.robot.limits.nominal_speed
        traj = create_trajectory(res.waypoints, nominal_speed=spd, duration=duration)
        return traj, res
