import math
import numpy as np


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


class RangeSensorArray:
    """
    Simulates a 6-ray Time-of-Flight (ToF) sensor array for localization.
    Coordinates follow REP-103: +X is Forward, +Y is Left.
    """

    def __init__(self, robot_cfg=None, max_range_m=3.0, resolution=0.05):
        self.max_range_m = float(max_range_m)
        self.resolution = float(resolution)
        self.max_range_px = max(1, int(np.ceil(self.max_range_m / self.resolution)))

        # Dimensions based on the main robot / chamfered octagon footprint
        length_m, width_m = _extract_robot_dimensions(robot_cfg)
        self.r_length_m = length_m
        self.r_size_m = width_m
        self.c_size_m = self.r_size_m * 0.3  # Chamfer size

        # 6 Sensor Angles in degrees relative to the robot's local REP-103 frame:
        # 0 (Front), +45 (Front-Left), -45 (Front-Right), +90 (Left), -90 (Right), 180 (Rear)
        self.sensor_angles_deg = np.array([0.0, 45.0, -45.0, 90.0, -90.0, 180.0], dtype=float)
        self.sensor_angles_rad = np.radians(self.sensor_angles_deg)
        self.num_sensors = len(self.sensor_angles_deg)

        hx = self.r_length_m / 2.0
        hy = self.r_size_m / 2.0
        chamfer = 0.70  # (R/2 - C/2) / (R/2)

        # Sensor local positions (x, y) in meters in REP-103 body frame
        self.sensor_local_pos = np.array(
            [
                [hx, 0.0],                        # Front (0 deg)
                [chamfer * hx, chamfer * hy],     # Front-Left (+45 deg)
                [chamfer * hx, -chamfer * hy],    # Front-Right (-45 deg)
                [0.0, hy],                        # Left (+90 deg)
                [0.0, -hy],                       # Right (-90 deg)
                [-hx, 0.0],                       # Rear (180 deg)
            ],
            dtype=float,
        )

    def simulate_readings(self, px, py, pyaw, grid):
        """
        Simulates raycasting for all 6 sensors from a single pose (px, py, pyaw) in pixel coordinates.
        Returns: Array of 6 distances in meters.
        """
        batch = self.simulate_readings_batch(
            np.array([px], dtype=float),
            np.array([py], dtype=float),
            np.array([pyaw], dtype=float),
            grid,
        )
        return batch[0]

    def simulate_readings_batch(self, px_arr, py_arr, pyaw_arr, grid):
        """
        Vectorized 2D raycasting across N particles simultaneously.
        px_arr, py_arr: (N,) positions in pixel coordinates.
        pyaw_arr: (N,) orientations in radians.
        grid: 2D numpy occupancy array (H, W).
        Returns: (N, 6) array of expected range distances in meters.
        """
        grid_h, grid_w = grid.shape
        px_col = np.asarray(px_arr, dtype=float).reshape(-1, 1)
        py_row = np.asarray(py_arr, dtype=float).reshape(-1, 1)
        pyaw = np.asarray(pyaw_arr, dtype=float).reshape(-1, 1)

        c = np.cos(pyaw)
        s = np.sin(pyaw)

        lx_px = (self.sensor_local_pos[:, 0] / self.resolution).reshape(1, self.num_sensors)
        ly_px = (self.sensor_local_pos[:, 1] / self.resolution).reshape(1, self.num_sensors)

        # Global sensor positions in pixels: (N, 6)
        start_x = px_col + (lx_px * c - ly_px * s)
        start_y = py_row + (lx_px * s + ly_px * c)

        # Global ray angles: (N, 6)
        ray_angles = pyaw + self.sensor_angles_rad.reshape(1, self.num_sensors)
        dir_x = np.cos(ray_angles)[..., np.newaxis]  # (N, 6, 1)
        dir_y = np.sin(ray_angles)[..., np.newaxis]  # (N, 6, 1)

        steps = np.arange(1, self.max_range_px + 1, dtype=float).reshape(1, 1, -1)  # (1, 1, S)
        test_x = np.floor(start_x[..., np.newaxis] + dir_x * steps).astype(int)
        test_y = np.floor(start_y[..., np.newaxis] + dir_y * steps).astype(int)

        out_of_bounds = (test_x < 0) | (test_x >= grid_w) | (test_y < 0) | (test_y >= grid_h)
        xc = np.clip(test_x, 0, grid_w - 1)
        yc = np.clip(test_y, 0, grid_h - 1)

        hits = out_of_bounds | (grid[yc, xc] != 0)
        has_hit = np.any(hits, axis=-1)
        first_idx = np.argmax(hits, axis=-1)

        step_dists_m = (steps.reshape(-1) * self.resolution)
        readings = np.where(has_hit, step_dists_m[first_idx], self.max_range_m)
        return readings


class MonteCarloLocalizer:
    """
    Vectorized 2D Particle Filter for localization on an occupancy grid (REP-103).
    """

    def __init__(
        self,
        occupancy_grid,
        resolution,
        robot_cfg=None,
        num_particles=250,
        max_range_m=3.0,
        origin_m=(0.0, 0.0),
        seed=42,
    ):
        self.grid = np.asarray(occupancy_grid, dtype=np.uint8)
        self.resolution = float(resolution)
        self.num_particles = int(num_particles)
        self.origin_x = float(origin_m[0])
        self.origin_y = float(origin_m[1])
        self.grid_h, self.grid_w = self.grid.shape
        self.rng = np.random.default_rng(seed)

        self.sensor_array = RangeSensorArray(
            robot_cfg,
            max_range_m=max_range_m,
            resolution=self.resolution,
        )

        self.particles = np.zeros((self.num_particles, 3), dtype=float)  # [x_m, y_m, theta_rad]
        self.weights = np.full(self.num_particles, 1.0 / self.num_particles, dtype=float)

        self._initialize_global()

    def _world_to_px(self, x_m, y_m):
        px = (x_m - self.origin_x) / self.resolution
        py = (y_m - self.origin_y) / self.resolution
        return px, py

    def _px_to_world(self, px, py):
        x_m = self.origin_x + (px + 0.5) * self.resolution
        y_m = self.origin_y + (py + 0.5) * self.resolution
        return x_m, y_m

    def _initialize_global(self):
        """Randomly scatters particles across all free space (Blind Wakeup)."""
        valid_y, valid_x = np.where(self.grid == 0)
        if len(valid_x) == 0:
            raise ValueError("No free space found in the occupancy grid.")

        random_indices = self.rng.integers(0, len(valid_x), size=self.num_particles)
        self.particles[:, 0], self.particles[:, 1] = self._px_to_world(
            valid_x[random_indices].astype(float),
            valid_y[random_indices].astype(float),
        )
        self.particles[:, 2] = self.rng.uniform(-np.pi, np.pi, size=self.num_particles)
        self.weights.fill(1.0 / self.num_particles)

    def initialize_local(self, pose_m, pos_std=0.08, theta_std=0.06):
        """Initializes particles around a known or approximate starting pose (x_m, y_m, theta_rad)."""
        x0, y0, th0 = float(pose_m[0]), float(pose_m[1]), float(pose_m[2])
        self.particles[:, 0] = self.rng.normal(x0, pos_std, size=self.num_particles)
        self.particles[:, 1] = self.rng.normal(y0, pos_std, size=self.num_particles)
        raw_th = self.rng.normal(th0, theta_std, size=self.num_particles)
        self.particles[:, 2] = np.arctan2(np.sin(raw_th), np.cos(raw_th))
        self.particles[0] = [x0, y0, th0]
        self.weights.fill(1.0 / self.num_particles)

    def predict(self, twist, dt, alpha=(0.08, 0.08, 0.05, 0.08)):
        """
        Propagates particles based on holonomic SE(2) odometry (twist = [v_x, v_y, omega]).
        Adds proportional motion noise across both longitudinal and lateral speeds.
        """
        if dt <= 0.0:
            return
        v_x, v_y, omega = float(twist[0]), float(twist[1]), float(twist[2])
        v_trans = math.hypot(v_x, v_y)

        if v_trans > 1e-6 or abs(omega) > 1e-6:
            std_vx = max(0.002, alpha[0] * abs(v_x) + 0.02 * abs(v_y) + alpha[1] * abs(omega))
            std_vy = max(0.002, alpha[0] * abs(v_y) + 0.02 * abs(v_x) + alpha[1] * abs(omega))
            std_w = max(0.002, alpha[2] * v_trans + alpha[3] * abs(omega))

            v_x_noisy = v_x + self.rng.normal(0.0, std_vx, size=self.num_particles)
            v_y_noisy = v_y + self.rng.normal(0.0, std_vy, size=self.num_particles)
            omega_noisy = omega + self.rng.normal(0.0, std_w, size=self.num_particles)
        else:
            v_x_noisy = np.full(self.num_particles, v_x)
            v_y_noisy = np.full(self.num_particles, v_y)
            omega_noisy = np.full(self.num_particles, omega)

        # Midpoint SE(2) kinematic integration
        th_mid = self.particles[:, 2] + 0.5 * omega_noisy * dt
        c = np.cos(th_mid)
        s = np.sin(th_mid)

        self.particles[:, 0] += (v_x_noisy * c - v_y_noisy * s) * dt
        self.particles[:, 1] += (v_x_noisy * s + v_y_noisy * c) * dt
        self.particles[:, 2] += omega_noisy * dt
        self.particles[:, 2] = np.arctan2(np.sin(self.particles[:, 2]), np.cos(self.particles[:, 2]))

    def update(self, measured_ranges, sigma_hit=0.12):
        """
        Vectorized particle weight update from 6-ray range measurements.
        """
        z_meas = np.asarray(measured_ranges, dtype=float).reshape(1, self.sensor_array.num_sensors)
        px_arr, py_arr = self._world_to_px(self.particles[:, 0], self.particles[:, 1])

        ix = np.floor(px_arr).astype(int)
        iy = np.floor(py_arr).astype(int)
        in_bounds = (ix >= 0) & (ix < self.grid_w) & (iy >= 0) & (iy < self.grid_h)
        ix_clip = np.clip(ix, 0, self.grid_w - 1)
        iy_clip = np.clip(iy, 0, self.grid_h - 1)
        valid_cell = in_bounds & (self.grid[iy_clip, ix_clip] == 0)

        # Vectorized raycast for all particles: (N, 6)
        z_exp = self.sensor_array.simulate_readings_batch(px_arr, py_arr, self.particles[:, 2], self.grid)

        max_r = self.sensor_array.max_range_m
        is_max_meas = z_meas >= (max_r - 1e-6)

        # Standard Gaussian likelihood for finite-range hits
        gauss_prob = np.exp(-0.5 * ((z_exp - z_meas) / sigma_hit) ** 2)
        # Max-range handling: high likelihood if expected is also near max_range, penalty otherwise
        max_prob = np.where(z_exp >= (max_r - 0.05), 1.0, 0.05)

        beam_prob = np.where(is_max_meas, max_prob, 0.95 * gauss_prob + 0.05)
        log_lik = np.sum(np.log(np.maximum(beam_prob, 1e-6)), axis=1)
        log_lik[~valid_cell] -= 25.0

        log_w = np.log(np.maximum(self.weights, 1e-30)) + log_lik
        log_w -= np.max(log_w)
        w = np.exp(log_w)
        weight_sum = float(np.sum(w))

        if weight_sum > 0.0 and np.isfinite(weight_sum):
            self.weights = w / weight_sum
        else:
            self._initialize_global()
            return

        # Systematic resampling if effective particle count drops below N/2
        n_eff = 1.0 / float(np.sum(np.square(self.weights)))
        if n_eff < self.num_particles / 2.0:
            self._resample()

    def _resample(self):
        """Low-variance systematic resampling with small roughening jitter."""
        positions = (self.rng.random() + np.arange(self.num_particles)) / self.num_particles
        cumulative_sum = np.cumsum(self.weights)
        cumulative_sum[-1] = 1.0
        indices = np.searchsorted(cumulative_sum, positions)

        self.particles = self.particles[indices].copy()
        # Mild roughening jitter prevents sample impoverishment
        self.particles[:, 0] += self.rng.normal(0.0, 0.005, size=self.num_particles)
        self.particles[:, 1] += self.rng.normal(0.0, 0.005, size=self.num_particles)
        dth = self.rng.normal(0.0, 0.005, size=self.num_particles)
        self.particles[:, 2] = np.arctan2(
            np.sin(self.particles[:, 2] + dth),
            np.cos(self.particles[:, 2] + dth),
        )
        self.weights.fill(1.0 / self.num_particles)

    def estimate(self):
        """Returns the estimated pose (x, y, theta) and positional standard deviation."""
        x = float(np.average(self.particles[:, 0], weights=self.weights))
        y = float(np.average(self.particles[:, 1], weights=self.weights))

        # Circular mean for angle
        sin_sum = float(np.average(np.sin(self.particles[:, 2]), weights=self.weights))
        cos_sum = float(np.average(np.cos(self.particles[:, 2]), weights=self.weights))
        theta = float(np.arctan2(sin_sum, cos_sum))

        # Positional standard deviation
        var_x = float(np.average((self.particles[:, 0] - x) ** 2, weights=self.weights))
        var_y = float(np.average((self.particles[:, 1] - y) ** 2, weights=self.weights))
        pos_std = float(np.sqrt(max(0.0, var_x + var_y)))

        return (x, y, theta), pos_std


if __name__ == "__main__":
    print("MCL module ready for integration.")