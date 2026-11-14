import numpy as np
import scipy.stats

class RangeSensorArray:
    """
    Simulates a 6-ray Time-of-Flight (ToF) sensor array for localization.
    Coordinates follow REP-103: +X is Forward, +Y is Left.
    """
    def __init__(self, robot_cfg, max_range_m=1.0, resolution=0.05):
        self.max_range_m = max_range_m
        self.resolution = resolution
        self.max_range_px = int(np.ceil(max_range_m / resolution))

        # Dimensions based on the chamfered octagon footprint
        self.r_size_m = getattr(robot_cfg, 'width', 0.40)
        self.c_size_m = self.r_size_m * 0.3 # Chamfer size

        # 6 Sensor Angles in degrees relative to the robot's local frame
        # REP-103: 0 (Front), 45 (Front-Left), 90 (Left), 135 (Rear-Left), 180 (Rear), etc.
        # Adjusted for the requested asymmetric placement:
        self.sensor_angles_deg = np.array([0, 45, -45, 90, -90, 180])
        self.num_sensors = len(self.sensor_angles_deg)

        # Sensor local positions (x, y) in meters
        self.sensor_local_pos = np.array([
            [self.r_size_m/2, 0],                                    # Front (0°)
            [self.r_size_m/2 - self.c_size_m/2, self.r_size_m/2 - self.c_size_m/2],   # Front-Left (45°)
            [self.r_size_m/2 - self.c_size_m/2, -(self.r_size_m/2 - self.c_size_m/2)],  # Front-Right (-45°)
            [0, self.r_size_m/2],                                    # Left (90°)
            [0, -self.r_size_m/2],                                   # Right (-90°)
            [-self.r_size_m/2, 0]                                    # Rear (180°)
        ])

    def simulate_readings(self, px, py, pyaw, grid):
        """
        Simulates raycasting for all sensors from a given pose (px, py, pyaw).
        px, py: position in pixels
        pyaw: orientation in radians
        grid: 2D numpy array (occupancy grid)
        Returns: Array of distances in meters.
        """
        grid_h, grid_w = grid.shape
        readings = np.full(self.num_sensors, self.max_range_m)

        # Convert local sensor positions to global coordinates
        c, s = np.cos(pyaw), np.sin(pyaw)
        rot_mat = np.array([[c, -s], [s, c]])
        global_sensor_pos_px = (np.dot(self.sensor_local_pos, rot_mat.T) / self.resolution) + np.array([px, py])

        # Calculate global ray angles
        global_ray_angles = pyaw + np.radians(self.sensor_angles_deg)

        for i in range(self.num_sensors):
            start_x, start_y = global_sensor_pos_px[i]
            angle = global_ray_angles[i]
            ray_dx = np.cos(angle)
            ray_dy = np.sin(angle)

            # Simple DDA raycast
            for step in range(1, self.max_range_px + 1):
                test_x = int(start_x + step * ray_dx)
                test_y = int(start_y + step * ray_dy)

                # Check boundaries and collisions
                if not (0 <= test_x < grid_w and 0 <= test_y < grid_h) or grid[test_y, test_x] == 1:
                    readings[i] = step * self.resolution
                    break

        return readings


class MonteCarloLocalizer:
    """
    2D Particle Filter for localization on an occupancy grid.
    """
    def __init__(self, occupancy_grid, resolution, robot_cfg, num_particles=250):
        self.grid = occupancy_grid
        self.resolution = resolution
        self.num_particles = num_particles
        self.grid_h, self.grid_w = self.grid.shape

        self.sensor_array = RangeSensorArray(robot_cfg, max_range_m=1.0, resolution=resolution)

        # Initialize particles uniformly across valid (free) grid cells
        self.particles = np.zeros((self.num_particles, 3)) # [x_m, y_m, theta_rad]
        self.weights = np.full(self.num_particles, 1.0 / self.num_particles)

        self._initialize_global()

    def _initialize_global(self):
        """Randomly scatters particles across all free space (Blind Wakeup)."""
        valid_y, valid_x = np.where(self.grid == 0)
        if len(valid_x) == 0:
            raise ValueError("No free space found in the occupancy grid.")

        random_indices = np.random.choice(len(valid_x), self.num_particles)
        self.particles[:, 0] = valid_x[random_indices] * self.resolution
        self.particles[:, 1] = valid_y[random_indices] * self.resolution
        self.particles[:, 2] = np.random.uniform(0, 2*np.pi, self.num_particles)

        self.weights.fill(1.0 / self.num_particles)

    def predict(self, twist, dt, alpha=(0.1, 0.1, 0.1, 0.1)):
        """
        Propagates particles based on odometry (twist = [v_x, v_y, omega]).
        Adds proportional motion noise.
        """
        v_x, v_y, omega = twist

        # Add noise to the velocity commands
        v_x_noisy = v_x + np.random.randn(self.num_particles) * (alpha[0]*abs(v_x) + alpha[1]*abs(omega))
        v_y_noisy = v_y + np.random.randn(self.num_particles) * (alpha[0]*abs(v_y) + alpha[1]*abs(omega))
        omega_noisy = omega + np.random.randn(self.num_particles) * (alpha[2]*abs(v_x) + alpha[3]*abs(omega))

        # Simple kinematic update
        c = np.cos(self.particles[:, 2])
        s = np.sin(self.particles[:, 2])

        self.particles[:, 0] += (v_x_noisy * c - v_y_noisy * s) * dt
        self.particles[:, 1] += (v_x_noisy * s + v_y_noisy * c) * dt
        self.particles[:, 2] += omega_noisy * dt

        # Normalize angles to [-pi, pi]
        self.particles[:, 2] = np.arctan2(np.sin(self.particles[:, 2]), np.cos(self.particles[:, 2]))

    def update(self, measured_ranges, sigma_hit=0.1):
        """
        Updates particle weights based on the difference between expected and measured sensor ranges.
        Handles the 1.0m max range condition.
        """
        for i in range(self.num_particles):
            px_m, py_m, pyaw = self.particles[i]
            px_px = px_m / self.resolution
            py_px = py_m / self.resolution

            # Penalize particles outside the map or inside walls
            if not (0 <= int(px_px) < self.grid_w and 0 <= int(py_px) < self.grid_h) or self.grid[int(py_px), int(px_px)] == 1:
                self.weights[i] = 1e-10
                continue

            expected_ranges = self.sensor_array.simulate_readings(px_px, py_px, pyaw, self.grid)

            prob = 1.0
            for z_expected, z_measured in zip(expected_ranges, measured_ranges):
                if z_measured >= self.sensor_array.max_range_m:
                    # If measured max range, particle is good IF it expects >= max range
                    if z_expected >= self.sensor_array.max_range_m - 0.05:
                         p_z = 1.0
                    else:
                         p_z = 0.01 # Penalty: particle expects a wall, but real sensor sees open space
                else:
                    # Normal Gaussian likelihood
                    p_z = scipy.stats.norm(z_expected, sigma_hit).pdf(z_measured)

                prob *= max(p_z, 1e-3) # Prevent zero probability

            self.weights[i] *= prob

        # Normalize weights
        weight_sum = np.sum(self.weights)
        if weight_sum > 0:
            self.weights /= weight_sum
        else:
            # If all particles are completely wrong, randomly reinitialize (kidnapped robot)
             self._initialize_global()

        # Systematic Resampling if effective N is too low
        n_eff = 1.0 / np.sum(np.square(self.weights))
        if n_eff < self.num_particles / 2.0:
            self._resample()

    def _resample(self):
        """Systematic Resampling."""
        positions = (np.random.random() + np.arange(self.num_particles)) / self.num_particles
        indices = np.zeros(self.num_particles, dtype=int)
        cumulative_sum = np.cumsum(self.weights)
        i, j = 0, 0
        while i < self.num_particles:
            if positions[i] < cumulative_sum[j]:
                indices[i] = j
                i += 1
            else:
                j += 1

        self.particles = self.particles[indices]
        self.weights.fill(1.0 / self.num_particles)

    def estimate(self):
        """Returns the estimated pose (x, y, theta) and positional standard deviation."""
        x = np.average(self.particles[:, 0], weights=self.weights)
        y = np.average(self.particles[:, 1], weights=self.weights)

        # Circular mean for angle
        sin_sum = np.average(np.sin(self.particles[:, 2]), weights=self.weights)
        cos_sum = np.average(np.cos(self.particles[:, 2]), weights=self.weights)
        theta = np.arctan2(sin_sum, cos_sum)

        # Calculate positional standard deviation
        var_x = np.average((self.particles[:, 0] - x)**2, weights=self.weights)
        var_y = np.average((self.particles[:, 1] - y)**2, weights=self.weights)
        pos_std = np.sqrt(var_x + var_y)

        return (x, y, theta), pos_std

if __name__ == '__main__':
    print("MCL module ready for integration.")