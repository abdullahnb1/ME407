import heapq
import math
import numpy as np
from scipy.interpolate import splprep, splev
from scipy.ndimage import distance_transform_edt


def _extract_robot_dimensions(robot_cfg):
    """Extracts (length, width) in meters from either nested RobotConfig or flat config objects."""
    if hasattr(robot_cfg, "chassis"):
        length = float(getattr(robot_cfg.chassis, "length", 0.36))
        width = float(getattr(robot_cfg.chassis, "width", 0.32))
        if hasattr(robot_cfg, "wheels"):
            width = max(width, float(getattr(robot_cfg.wheels, "total_width", width)))
        return length, width
    length = float(getattr(robot_cfg, "length", 0.36))
    width = float(getattr(robot_cfg, "width", 0.32))
    return length, width


class AStarPathPlanner:
    """
    A* Path Planner with Exponential EDT Costmap and Collision-Checked B-Spline Smoothing.
    Operates in REP-103 coordinates (+X Forward, +Y Left).
    """

    # Rapor kriterini karşılamak için safety_margin=0.10 yapıldı (100mm clearance)
    def __init__(
        self,
        occupancy_grid,
        resolution,
        robot_cfg=None,
        safety_margin=0.10,
        origin_m=(0.0, 0.0),
    ):
        self.grid = np.asarray(occupancy_grid, dtype=np.uint8)
        self.resolution = float(resolution)
        self.origin_x = float(origin_m[0])
        self.origin_y = float(origin_m[1])
        self.grid_h, self.grid_w = self.grid.shape

        # Extract robot dimensions (supporting both nested RobotConfig.chassis and flat attributes)
        self.robot_length, self.robot_width = _extract_robot_dimensions(robot_cfg)

        # Calculate inflation radius in meters (using the largest dimension + 100mm safety margin)
        self.safety_margin = float(safety_margin)
        self.r_inflate = max(self.robot_width, self.robot_length) / 2.0 + self.safety_margin

        self.costmap = None
        self.distance_map_m = None
        self._build_costmap()

    def _build_costmap(self):
        """Vectorized metric costmap generation."""
        # 1. Distance Transform (Euclidean distance to nearest obstacle in meters)
        dist_px = distance_transform_edt(1 - self.grid)
        dist_m = dist_px * self.resolution
        self.distance_map_m = dist_m

        self.costmap = np.zeros_like(self.grid, dtype=float)

        # 2. Hard inflation (Lethal obstacles)
        collision_mask = dist_m <= self.r_inflate
        safe_mask = ~collision_mask

        self.costmap[collision_mask] = np.inf

        # 3. Soft corridor-centering cost (Exponential decay)
        # c_soft is scaled to metric steps (~5.0) to balance with A* distance heuristic
        c_soft = 5.0
        decay_factor = 5.0
        self.costmap[safe_mask] = c_soft * np.exp(-decay_factor * (dist_m[safe_mask] - self.r_inflate))

    def _world_to_rc(self, x_m, y_m):
        col = int(math.floor((float(x_m) - self.origin_x) / self.resolution))
        row = int(math.floor((float(y_m) - self.origin_y) / self.resolution))
        row = max(0, min(self.grid_h - 1, row))
        col = max(0, min(self.grid_w - 1, col))
        return (row, col)

    def _rc_to_world(self, row, col):
        x_m = self.origin_x + (float(col) + 0.5) * self.resolution
        y_m = self.origin_y + (float(row) + 0.5) * self.resolution
        return x_m, y_m

    def _find_nearest_free_cell(self, rc, max_radius_px=15):
        r0, c0 = rc
        if np.isfinite(self.costmap[r0, c0]):
            return (r0, c0)
        best = None
        best_d2 = float("inf")
        for dr in range(-max_radius_px, max_radius_px + 1):
            for dc in range(-max_radius_px, max_radius_px + 1):
                nr, nc = r0 + dr, c0 + dc
                if 0 <= nr < self.grid_h and 0 <= nc < self.grid_w and np.isfinite(self.costmap[nr, nc]):
                    d2 = dr * dr + dc * dc
                    if d2 < best_d2:
                        best_d2 = d2
                        best = (nr, nc)
        return best

    def plan(self, start_m, goal_m, max_waypoints=20):
        """
        Plans a path from start to goal.
        start_m, goal_m: (x_m, y_m) or (x_m, y_m, theta_rad)
        Returns list of waypoints [{'x': float, 'y': float, 'theta': float}, ...]
        """
        start_px = self._find_nearest_free_cell(self._world_to_rc(start_m[0], start_m[1]))
        goal_px = self._find_nearest_free_cell(self._world_to_rc(goal_m[0], goal_m[1]))

        if start_px is None:
            print("Warning: Start position is inside an obstacle or inflation zone.")
            return []
        if goal_px is None:
            print("Warning: Goal position is inside an obstacle or inflation zone.")
            return []

        neighbors = [(0, 1), (1, 0), (0, -1), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)]
        open_set = []
        heapq.heappush(open_set, (0.0, start_px))

        came_from = {}
        g_score = {start_px: 0.0}
        closed_set = set()

        while open_set:
            _, current = heapq.heappop(open_set)

            if current == goal_px:
                return self._reconstruct_and_smooth(
                    came_from,
                    current,
                    start_px,
                    start_m=start_m,
                    goal_m=goal_m,
                    max_waypoints=max_waypoints,
                )

            if current in closed_set:
                continue
            closed_set.add(current)

            for dx, dy in neighbors:
                neighbor = (current[0] + dy, current[1] + dx)

                if not (0 <= neighbor[0] < self.grid_h and 0 <= neighbor[1] < self.grid_w):
                    continue
                if neighbor in closed_set or not np.isfinite(self.costmap[neighbor[0], neighbor[1]]):
                    continue

                # Prevent diagonal corner-cutting across blocked orthogonal cells
                if dx != 0 and dy != 0:
                    if not (
                        np.isfinite(self.costmap[current[0] + dy, current[1]])
                        and np.isfinite(self.costmap[current[0], current[1] + dx])
                    ):
                        continue

                # Metric step cost
                step_dist_m = math.hypot(dx, dy) * self.resolution
                move_cost = step_dist_m + self.costmap[neighbor[0], neighbor[1]] * self.resolution

                tentative_g = g_score[current] + move_cost

                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g

                    # Heuristic: Euclidean distance in meters
                    h_score = math.hypot(
                        (goal_px[1] - neighbor[1]) * self.resolution,
                        (goal_px[0] - neighbor[0]) * self.resolution,
                    )
                    f_score = tentative_g + h_score
                    heapq.heappush(open_set, (f_score, neighbor))

        print("Path planner failed to find a valid route.")
        return []

    def _reconstruct_and_smooth(
        self,
        came_from,
        current,
        start,
        start_m=None,
        goal_m=None,
        max_waypoints=20,
    ):
        """Reconstructs path, iteratively applies B-Spline smoothing, checks collisions, calculates headings."""
        path_px = []
        while current in came_from:
            path_px.append(current)
            current = came_from[current]
        path_px.append(start)
        path_px = path_px[::-1]  # Reverse to start->goal

        y_coords = np.array([p[0] + 0.5 for p in path_px], dtype=float)
        x_coords = np.array([p[1] + 0.5 for p in path_px], dtype=float)

        if len(path_px) < 4:
            return self._format_waypoints(x_coords, y_coords, start_m, goal_m, max_waypoints)

        # Iterative Tension Loop for Collision-Free Smoothing
        smoothing_factor = 5.0
        min_smoothing = 0.1

        while smoothing_factor >= min_smoothing:
            try:
                tck, _ = splprep([x_coords, y_coords], s=smoothing_factor)
                u_new = np.linspace(0.0, 1.0, max(100, len(path_px) * 3))
                smooth_x, smooth_y = splev(u_new, tck)
                smooth_x = np.asarray(smooth_x, dtype=float)
                smooth_y = np.asarray(smooth_y, dtype=float)

                # Collision & boundary check
                collision_free = True
                for sx, sy in zip(smooth_x, smooth_y):
                    r_idx = int(math.floor(sy))
                    c_idx = int(math.floor(sx))
                    if (
                        not (0 <= r_idx < self.grid_h and 0 <= c_idx < self.grid_w)
                        or not np.isfinite(self.costmap[r_idx, c_idx])
                    ):
                        collision_free = False
                        break

                if collision_free:
                    return self._format_waypoints(smooth_x, smooth_y, start_m, goal_m, max_waypoints)
                else:
                    smoothing_factor *= 0.5

            except Exception:
                return self._format_waypoints(x_coords, y_coords, start_m, goal_m, max_waypoints)

        return self._format_waypoints(x_coords, y_coords, start_m, goal_m, max_waypoints)

    def _format_waypoints(self, x_px, y_px, start_m=None, goal_m=None, max_waypoints=20):
        """Converts pixel paths back to meters, unwraps yaw angles, and subsamples control waypoints."""
        x_m = self.origin_x + np.asarray(x_px, dtype=float) * self.resolution
        y_m = self.origin_y + np.asarray(y_px, dtype=float) * self.resolution

        if start_m is not None:
            x_m[0] = float(start_m[0])
            y_m[0] = float(start_m[1])
        if goal_m is not None:
            x_m[-1] = float(goal_m[0])
            y_m[-1] = float(goal_m[1])

        # Calculate unwrapped headings via gradients
        dx = np.gradient(x_m)
        dy = np.gradient(y_m)
        headings = np.unwrap(np.arctan2(dy, dx))

        # Subsample to a clean number of control points for CubicSplineTrajectory
        if max_waypoints is not None and len(x_m) > max_waypoints:
            idx = np.unique(np.linspace(0, len(x_m) - 1, int(max_waypoints)).round().astype(int))
            x_m = x_m[idx]
            y_m = y_m[idx]
            headings = headings[idx]

        waypoints = []
        for i in range(len(x_m)):
            waypoints.append(
                {
                    "x": round(float(x_m[i]), 4),
                    "y": round(float(y_m[i]), 4),
                    "theta": round(float(headings[i]), 4),
                }
            )

        return waypoints


if __name__ == "__main__":
    print("Path Planner module ready for integration.")