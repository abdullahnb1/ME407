import numpy as np
import heapq
from scipy.ndimage import distance_transform_edt
from scipy.interpolate import splprep, splev
import math

class AStarPathPlanner:
    """
    A* Path Planner with Exponential EDT Costmap and Collision-Checked B-Spline Smoothing.
    Operates in REP-103 coordinates (+X Forward, +Y Left).
    """
    # Rapor kriterini karşılamak için safety_margin=0.10 yapıldı (100mm clearance)
    def __init__(self, occupancy_grid, resolution, robot_cfg, safety_margin=0.10):
        self.grid = occupancy_grid
        self.resolution = resolution
        self.grid_h, self.grid_w = self.grid.shape

        # Extract robot dimensions (falling back to defaults if attributes are missing)
        self.robot_length = getattr(robot_cfg, 'length', 0.40)
        self.robot_width = getattr(robot_cfg, 'width', 0.40)

        # Calculate inflation radius in meters (using the largest dimension for safety)
        self.r_inflate = max(self.robot_width, self.robot_length) / 2.0 + safety_margin

        self.costmap = None
        self._build_costmap()

    def _build_costmap(self):
        """Vectorized metric costmap generation."""
        # 1. Distance Transform (Euclidean distance to nearest obstacle in pixels)
        dist_px = distance_transform_edt(1 - self.grid)
        dist_m = dist_px * self.resolution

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

    def plan(self, start_m, goal_m):
        """
        Plans a path from start to goal.
        start_m, goal_m: (x_m, y_m)
        Returns list of waypoints [{'x': float, 'y': float, 'theta': float}, ...]
        """
        # Convert meters to pixels (assuming standard matrix mapping where X is col, Y is row)
        start_px = (int(start_m[1] / self.resolution), int(start_m[0] / self.resolution)) # (row, col)
        goal_px = (int(goal_m[1] / self.resolution), int(goal_m[0] / self.resolution))

        if self.costmap[start_px[0], start_px[1]] == np.inf:
            print("Warning: Start position is inside an obstacle or inflation zone.")
            return []
        if self.costmap[goal_px[0], goal_px[1]] == np.inf:
            print("Warning: Goal position is inside an obstacle or inflation zone.")
            return []

        neighbors = [(0,1), (1,0), (0,-1), (-1,0), (1,1), (1,-1), (-1,1), (-1,-1)]
        open_set = []
        heapq.heappush(open_set, (0.0, start_px))

        came_from = {}
        g_score = {start_px: 0.0}
        closed_set = set()

        while open_set:
            current_f, current = heapq.heappop(open_set)

            if current == goal_px:
                return self._reconstruct_and_smooth(came_from, current, start_px)

            if current in closed_set:
                continue
            closed_set.add(current)

            for dx, dy in neighbors:
                neighbor = (current[0] + dy, current[1] + dx)

                if not (0 <= neighbor[0] < self.grid_h and 0 <= neighbor[1] < self.grid_w):
                    continue
                if neighbor in closed_set or self.costmap[neighbor[0], neighbor[1]] == np.inf:
                    continue

                # Metric step cost
                step_dist_m = np.sqrt(dx**2 + dy**2) * self.resolution
                move_cost = step_dist_m + self.costmap[neighbor[0], neighbor[1]] * self.resolution

                tentative_g = g_score[current] + move_cost

                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g

                    # Heuristic: Euclidean distance in meters
                    h_score = np.hypot((goal_px[1] - neighbor[1]) * self.resolution,
                                       (goal_px[0] - neighbor[0]) * self.resolution)
                    f_score = tentative_g + h_score
                    heapq.heappush(open_set, (f_score, neighbor))

        print("Path planner failed to find a valid route.")
        return []

    def _reconstruct_and_smooth(self, came_from, current, start):
        """Reconstructs path, iteratively applies B-Spline smoothing, checks collisions, calculates headings."""
        path_px = []
        while current in came_from:
            path_px.append(current)
            current = came_from[current]
        path_px.append(start)
        path_px = path_px[::-1] # Reverse to start->goal

        if len(path_px) < 4:
            # Too short for a cubic spline, just return raw with headings
            return self._format_waypoints(np.array([p[1] for p in path_px]), np.array([p[0] for p in path_px]))

        y_coords = np.array([p[0] for p in path_px])
        x_coords = np.array([p[1] for p in path_px])

        # Iterative Tension Loop for Collision-Free Smoothing
        smoothing_factor = 5.0
        min_smoothing = 0.1

        while smoothing_factor >= min_smoothing:
            try:
                # Generate spline with current tension
                tck, u = splprep([x_coords, y_coords], s=smoothing_factor)
                u_new = np.linspace(0, 1.0, max(100, len(path_px) * 3))
                smooth_x, smooth_y = splev(u_new, tck)

                # Collision Check
                collision_free = True
                for sx, sy in zip(smooth_x, smooth_y):
                    # If any point on the curve hits the lethal inflation zone
                    if self.costmap[int(round(sy)), int(round(sx))] == np.inf:
                        collision_free = False
                        break

                if collision_free:
                    if smoothing_factor < 5.0:
                        print(f"Notice: Spline dynamically tightened (s={smoothing_factor:.2f}) to avoid obstacle clipping.")
                    return self._format_waypoints(smooth_x, smooth_y)
                else:
                    # Spline hit a wall: pull the curve tighter to the safe A* points by halving the smoothing
                    smoothing_factor *= 0.5

            except Exception as e:
                print(f"Notice: Spline smoothing failed ({e}). Falling back to raw A* waypoints.")
                return self._format_waypoints(x_coords, y_coords)

        # If it reaches here, even the tightest spline failed (extreme edge case)
        print("Notice: Could not find collision-free smooth spline. Falling back to raw A* waypoints.")
        return self._format_waypoints(x_coords, y_coords)

    def _format_waypoints(self, x_px, y_px):
        """Converts pixel paths back to meters and computes yaw angles."""
        waypoints = []

        x_m = x_px * self.resolution
        y_m = y_px * self.resolution

        # Calculate headings via gradients
        dx = np.gradient(x_m)
        dy = np.gradient(y_m)
        headings = np.arctan2(dy, dx)

        for i in range(len(x_m)):
            waypoints.append({
                'x': float(x_m[i]),
                'y': float(y_m[i]),
                'theta': float(headings[i])
            })

        return waypoints


# ==========================================
# TEST BLOCK (Runs only if script is executed directly)
# ==========================================
if __name__ == '__main__':
    print("Path Planner module ready for integration.")