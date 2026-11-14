"""6-ray ToF rangefinder simulation via MuJoCo mj_ray and 2D Monte Carlo Localization (MCL)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple, Union

import mujoco
import numpy as np
from scipy.ndimage import gaussian_filter

from mecanum_sim.config import RobotConfig
from mecanum_sim.path_planner import OccupancyGrid2D


@dataclass
class SensorMount:
    """Mounting specification for a planar range sensor in the REP-103 robot body frame (+X front, +Y left)."""

    name: str
    local_x: float
    local_y: float
    local_angle_rad: float


class RangeSensorArray:
    """Simulates the 6-sensor ToF array from working/location_finding.py in REP-103 coordinates using mj_ray."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        robot_config: RobotConfig,
        max_range: float = 3.0,
        noise_std: float = 0.0,
        z_height: float = 0.15,
        seed: Optional[int] = 42,
    ):
        self.model = model
        self.data = data
        self.robot = robot_config
        self.max_range = float(max_range)
        self.noise_std = max(0.0, float(noise_std))
        self.z_height = float(z_height)
        self.rng = np.random.default_rng(seed)

        self.base_id = self.model.body("base_link").id

        # Parametric octagonal chamfer mounts scaled to robot chassis footprint (REP-103: +X Forward, +Y Left)
        hx = float(self.robot.chassis.length) / 2.0
        hy = max(float(self.robot.chassis.width), float(self.robot.wheels.total_width)) / 2.0
        chamfer_scale = 0.70  # Matches working/location_finding.py (R/2 - C/2) / (R/2) = (4.0 - 1.2) / 4.0 = 0.70

        self.sensors: List[SensorMount] = [
            SensorMount("front", +hx, 0.0, 0.0),
            SensorMount("front_left", +chamfer_scale * hx, +chamfer_scale * hy, +math.pi / 4.0),
            SensorMount("front_right", +chamfer_scale * hx, -chamfer_scale * hy, -math.pi / 4.0),
            SensorMount("left", 0.0, +hy, +math.pi / 2.0),
            SensorMount("right", 0.0, -hy, -math.pi / 2.0),
            SensorMount("rear", -hx, 0.0, math.pi),
        ]

        self._local_xy = np.array([[s.local_x, s.local_y] for s in self.sensors], dtype=float)  # (6, 2)
        self._local_angles = np.array([s.local_angle_rad for s in self.sensors], dtype=float)  # (6,)

    def _get_base_pose_2d(self) -> Tuple[float, float, float, float]:
        """Returns (x, y, z, yaw) of base_link in world frame."""
        pos = self.data.xpos[self.base_id]
        quat = self.data.xquat[self.base_id]
        qw, qx, qy, qz = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return float(pos[0]), float(pos[1]), float(pos[2]), yaw

    def read_ranges(self, add_noise: bool = True) -> np.ndarray:
        """Casts 6 horizontal rays in MuJoCo via mj_ray and returns clamped range measurements in meters."""
        rx, ry, rz, yaw = self._get_base_pose_2d()
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        z_ray = max(self.z_height, rz + 0.08)

        ranges = np.empty(len(self.sensors), dtype=float)
        geomid_out = np.zeros(1, dtype=np.int32)

        for i, sensor in enumerate(self.sensors):
            sx_w = rx + (sensor.local_x * cos_y - sensor.local_y * sin_y)
            sy_w = ry + (sensor.local_x * sin_y + sensor.local_y * cos_y)
            ray_yaw = yaw + sensor.local_angle_rad

            pnt = np.array([sx_w, sy_w, z_ray], dtype=np.float64)
            vec = np.array([math.cos(ray_yaw), math.sin(ray_yaw), 0.0], dtype=np.float64)

            dist = float(
                mujoco.mj_ray(
                    self.model,
                    self.data,
                    pnt,
                    vec,
                    None,
                    1,  # flg_static=1: include static worldbody geoms
                    self.base_id,  # bodyexclude: exclude base_link body
                    geomid_out,
                )
            )
            if dist < 0.0 or dist > self.max_range:
                dist = self.max_range

            if add_noise and self.noise_std > 0.0 and dist < self.max_range:
                dist = float(np.clip(dist + self.rng.normal(0.0, self.noise_std), 0.0, self.max_range))

            ranges[i] = dist

        return ranges

    def raycast_grid_batch(
        self,
        particles: np.ndarray,
        occupancy_grid: OccupancyGrid2D,
        step_size: Optional[float] = None,
    ) -> np.ndarray:
        """Vectorized 2D raycasting of all 6 sensors for N particles (N, 3) on OccupancyGrid2D.

        Returns:
            predicted_ranges of shape (N, 6) in meters.
        """
        pts = np.asarray(particles, dtype=float).reshape(-1, 3)
        n_p = pts.shape[0]
        px = pts[:, 0:1]  # (N, 1)
        py = pts[:, 1:2]  # (N, 1)
        pth = pts[:, 2:3]  # (N, 1)

        cos_th = np.cos(pth)  # (N, 1)
        sin_th = np.sin(pth)  # (N, 1)

        lx = self._local_xy[:, 0].reshape(1, 6)  # (1, 6)
        ly = self._local_xy[:, 1].reshape(1, 6)  # (1, 6)

        # Sensor mounts in world frame: (N, 6)
        sx_w = px + (lx * cos_th - ly * sin_th)
        sy_w = py + (lx * sin_th + ly * cos_th)

        # Ray angles in world frame: (N, 6)
        ray_ang = pth + self._local_angles.reshape(1, 6)
        dir_x = np.cos(ray_ang)[..., np.newaxis]  # (N, 6, 1)
        dir_y = np.sin(ray_ang)[..., np.newaxis]  # (N, 6, 1)

        step = step_size or (0.5 * occupancy_grid.resolution)
        num_steps = max(2, int(math.ceil(self.max_range / step)) + 1)
        t_steps = np.linspace(0.0, self.max_range, num_steps).reshape(1, 1, num_steps)  # (1, 1, S)

        # Ray sample coordinates: (N, 6, S)
        rx = sx_w[..., np.newaxis] + dir_x * t_steps
        ry = sy_w[..., np.newaxis] + dir_y * t_steps

        cols = np.floor((rx - occupancy_grid.x_min) / occupancy_grid.resolution).astype(int)
        rows = np.floor((ry - occupancy_grid.y_min) / occupancy_grid.resolution).astype(int)

        out_of_bounds = (
            (rows < 0)
            | (rows >= occupancy_grid.rows)
            | (cols < 0)
            | (cols >= occupancy_grid.cols)
        )
        rows_clip = np.clip(rows, 0, occupancy_grid.rows - 1)
        cols_clip = np.clip(cols, 0, occupancy_grid.cols - 1)

        hits = out_of_bounds | (occupancy_grid.grid[rows_clip, cols_clip] != 0)
        has_hit = np.any(hits, axis=-1)  # (N, 6)
        first_idx = np.argmax(hits, axis=-1)  # (N, 6)

        t_flat = t_steps.reshape(-1)
        pred_ranges = np.where(has_hit, t_flat[first_idx], self.max_range)
        return pred_ranges


class MonteCarloLocalizer:
    """2D Monte Carlo Localization (Particle Filter) fusing SE(2) wheel odometry and 6-ray ToF measurements."""

    def __init__(
        self,
        occupancy_grid: OccupancyGrid2D,
        sensor_array: RangeSensorArray,
        num_particles: int = 250,
        sigma_hit: float = 0.12,
        z_rand: float = 0.05,
        motion_noise: Tuple[float, float, float] = (0.06, 0.06, 0.05),
        seed: Optional[int] = 42,
    ):
        if num_particles < 10:
            raise ValueError(f"num_particles must be >= 10, got {num_particles}")
        self.occ = occupancy_grid
        self.sensor_array = sensor_array
        self.num_particles = int(num_particles)
        self.sigma_hit = max(0.02, float(sigma_hit))
        self.z_rand = float(np.clip(z_rand, 1e-4, 0.5))
        self.motion_noise = tuple(float(x) for x in motion_noise)
        self.rng = np.random.default_rng(seed)

        # Precompute distance map for free-space sampling and obstacle rejection
        from scipy.ndimage import distance_transform_edt
        self._dist_m = distance_transform_edt(1 - self.occ.grid) * self.occ.resolution
        half_w = max(
            float(self.sensor_array.robot.chassis.width),
            float(self.sensor_array.robot.wheels.total_width),
        ) / 2.0
        self._min_clearance = half_w

        self.particles = np.zeros((self.num_particles, 3), dtype=float)
        self.weights = np.full(self.num_particles, 1.0 / self.num_particles, dtype=float)

    def initialize_local(
        self,
        pose: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        pos_std: float = 0.08,
        theta_std: float = 0.06,
        yaw_std: Optional[float] = None,
    ) -> None:
        """Initializes particle cloud around a known or approximate starting pose."""
        if yaw_std is not None:
            theta_std = float(yaw_std)
        x0, y0, th0 = float(pose[0]), float(pose[1]), float(pose[2])
        self.particles[:, 0] = self.rng.normal(x0, pos_std, size=self.num_particles)
        self.particles[:, 1] = self.rng.normal(y0, pos_std, size=self.num_particles)
        raw_th = self.rng.normal(th0, theta_std, size=self.num_particles)
        self.particles[:, 2] = np.arctan2(np.sin(raw_th), np.cos(raw_th))
        # Ensure first particle is at exact nominal pose
        self.particles[0] = [x0, y0, th0]
        self.weights.fill(1.0 / self.num_particles)

    def initialize_global(
        self,
        fixed_theta: Optional[float] = None,
    ) -> None:
        """Uniformly initializes particles across all collision-free cells ('T=0: Blind Wakeup')."""
        free_rows, free_cols = np.where(self._dist_m > self._min_clearance)
        if len(free_rows) == 0:
            free_rows, free_cols = np.where(self.occ.grid == 0)

        chosen = self.rng.integers(0, len(free_rows), size=self.num_particles)
        r_idx = free_rows[chosen]
        c_idx = free_cols[chosen]

        xs = self.occ.x_min + (c_idx + self.rng.uniform(0.0, 1.0, size=self.num_particles)) * self.occ.resolution
        ys = self.occ.y_min + (r_idx + self.rng.uniform(0.0, 1.0, size=self.num_particles)) * self.occ.resolution

        if fixed_theta is not None:
            ths = self.rng.normal(float(fixed_theta), 0.15, size=self.num_particles)
            ths = np.arctan2(np.sin(ths), np.cos(ths))
        else:
            # Sample cardinal directions + jitter to accelerate symmetry breaking in rectilinear rooms
            cardinal = self.rng.choice([0.0, 0.5 * math.pi, math.pi, -0.5 * math.pi], size=self.num_particles)
            ths = cardinal + self.rng.normal(0.0, 0.25, size=self.num_particles)
            ths = np.arctan2(np.sin(ths), np.cos(ths))

        self.particles[:, 0] = xs
        self.particles[:, 1] = ys
        self.particles[:, 2] = ths
        self.weights.fill(1.0 / self.num_particles)

    def predict(
        self,
        body_twist: Union[np.ndarray, Tuple[float, float, float], List[float]],
        dt: float,
    ) -> None:
        """Propagates particles through midpoint SE(2) odometry motion model with proportional noise."""
        if dt <= 0.0:
            return
        vx, vy, wz = float(body_twist[0]), float(body_twist[1]), float(body_twist[2])
        dx_b = vx * dt
        dy_b = vy * dt
        dth = wz * dt

        trans_mag = math.hypot(dx_b, dy_b)
        rot_mag = abs(dth)

        # Add proportional process noise only when moving
        if trans_mag > 1e-6 or rot_mag > 1e-6:
            sx = max(0.001, self.motion_noise[0] * trans_mag + 0.01 * rot_mag)
            sy = max(0.001, self.motion_noise[1] * trans_mag + 0.01 * rot_mag)
            sth = max(0.001, self.motion_noise[2] * rot_mag + 0.02 * trans_mag)

            noisy_dx = dx_b + self.rng.normal(0.0, sx, size=self.num_particles)
            noisy_dy = dy_b + self.rng.normal(0.0, sy, size=self.num_particles)
            noisy_dth = dth + self.rng.normal(0.0, sth, size=self.num_particles)
        else:
            noisy_dx = np.full(self.num_particles, dx_b)
            noisy_dy = np.full(self.num_particles, dy_b)
            noisy_dth = np.full(self.num_particles, dth)

        th_mid = self.particles[:, 2] + 0.5 * noisy_dth
        cos_m = np.cos(th_mid)
        sin_m = np.sin(th_mid)

        self.particles[:, 0] += noisy_dx * cos_m - noisy_dy * sin_m
        self.particles[:, 1] += noisy_dx * sin_m + noisy_dy * cos_m
        new_th = self.particles[:, 2] + noisy_dth
        self.particles[:, 2] = np.arctan2(np.sin(new_th), np.cos(new_th))

    def update(self, measured_ranges: Union[np.ndarray, List[float]]) -> None:
        """Updates particle weights using 6-ray range likelihood model and resamples when Neff < N/2."""
        z_meas = np.asarray(measured_ranges, dtype=float).reshape(1, 6)
        z_pred = self.sensor_array.raycast_grid_batch(self.particles, self.occ)  # (N, 6)

        diff = z_pred - z_meas
        gauss = np.exp(-0.5 * (diff / self.sigma_hit) ** 2)
        beam_prob = (1.0 - self.z_rand) * gauss + self.z_rand  # (N, 6)
        log_lik = np.sum(np.log(np.maximum(beam_prob, 1e-12)), axis=1)  # (N,)

        # Penalize particles inside obstacles or outside arena bounds
        cols = np.floor((self.particles[:, 0] - self.occ.x_min) / self.occ.resolution).astype(int)
        rows = np.floor((self.particles[:, 1] - self.occ.y_min) / self.occ.resolution).astype(int)
        in_bounds = (
            (rows >= 0)
            & (rows < self.occ.rows)
            & (cols >= 0)
            & (cols < self.occ.cols)
        )
        rows_c = np.clip(rows, 0, self.occ.rows - 1)
        cols_c = np.clip(cols, 0, self.occ.cols - 1)
        invalid = (~in_bounds) | (self.occ.grid[rows_c, cols_c] != 0)
        log_lik[invalid] -= 30.0

        log_w = np.log(np.maximum(self.weights, 1e-30)) + log_lik
        log_w -= np.max(log_w)
        w = np.exp(log_w)
        w_sum = float(np.sum(w))
        if w_sum <= 0.0 or not math.isfinite(w_sum):
            self.weights.fill(1.0 / self.num_particles)
        else:
            self.weights = w / w_sum

        # Effective sample size check and systematic resampling
        n_eff = 1.0 / float(np.sum(self.weights ** 2))
        if n_eff < 0.5 * self.num_particles:
            self._systematic_resample()

    def _systematic_resample(self) -> None:
        """Low-variance systematic resampler with mild roughening jitter."""
        n = self.num_particles
        positions = (np.arange(n, dtype=float) + float(self.rng.uniform(0.0, 1.0))) / float(n)
        cumsum = np.cumsum(self.weights)
        cumsum[-1] = 1.0
        indices = np.searchsorted(cumsum, positions)

        self.particles = self.particles[indices].copy()
        # Small roughening jitter to prevent particle collapse
        self.particles[:, 0] += self.rng.normal(0.0, 0.006, size=n)
        self.particles[:, 1] += self.rng.normal(0.0, 0.006, size=n)
        dth = self.rng.normal(0.0, 0.006, size=n)
        self.particles[:, 2] = np.arctan2(
            np.sin(self.particles[:, 2] + dth),
            np.cos(self.particles[:, 2] + dth),
        )
        self.weights.fill(1.0 / float(n))

    def estimate(self) -> Tuple[float, float, float]:
        """Returns weighted mean (est_x, est_y, est_theta) in REP-103 world coordinates."""
        w = self.weights
        est_x = float(np.sum(w * self.particles[:, 0]))
        est_y = float(np.sum(w * self.particles[:, 1]))
        sin_sum = float(np.sum(w * np.sin(self.particles[:, 2])))
        cos_sum = float(np.sum(w * np.cos(self.particles[:, 2])))
        est_th = math.atan2(sin_sum, cos_sum)
        return est_x, est_y, est_th

    def uncertainty(self) -> float:
        """Returns weighted positional standard deviation (sqrt(var_x + var_y)) in meters."""
        est_x, est_y, _ = self.estimate()
        dx = self.particles[:, 0] - est_x
        dy = self.particles[:, 1] - est_y
        var_xy = float(np.sum(self.weights * (dx * dx + dy * dy)))
        return math.sqrt(max(0.0, var_xy))

    def get_belief_heatmap(self, sigma: float = 2.0) -> np.ndarray:
        """Bins weighted particles onto the 2D occupancy grid and applies Gaussian smoothing (as in working/location_finding.py)."""
        heatmap = np.zeros((self.occ.rows, self.occ.cols), dtype=float)
        cols = np.floor((self.particles[:, 0] - self.occ.x_min) / self.occ.resolution).astype(int)
        rows = np.floor((self.particles[:, 1] - self.occ.y_min) / self.occ.resolution).astype(int)
        valid = (rows >= 0) & (rows < self.occ.rows) & (cols >= 0) & (cols < self.occ.cols)
        np.add.at(heatmap, (rows[valid], cols[valid]), self.weights[valid])
        if sigma > 0.0:
            heatmap = gaussian_filter(heatmap, sigma=sigma)
        return heatmap
