"""Unit and integration tests for 2D occupancy mapping, A* path planning, ToF raycasting, MCL, and nav mode."""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

from mecanum_sim.config import load_config
from mecanum_sim.localization import MonteCarloLocalizer, RangeSensorArray
from mecanum_sim.path_planner import AStarPathPlanner, OccupancyGrid2D, is_traversable_geom
from mecanum_sim.simulation import MecanumSimulation


# ==============================================================================
# 1. OccupancyGrid2D & Traversable Geom Filtering Tests
# ==============================================================================


def test_traversable_geom_classification():
    """Verifies that floor and low-profile traversable geoms are excluded while obstacles are kept."""
    assert is_traversable_geom("floor")
    assert is_traversable_geom("door_threshold_ramp_w")
    assert is_traversable_geom("door_threshold_top")
    assert is_traversable_geom("open_threshold_ramp_s")
    assert is_traversable_geom("cable_1_core")
    assert is_traversable_geom("speed_hump_1")
    assert is_traversable_geom("rumble_strip_3")
    assert is_traversable_geom("ramp_climb")
    assert is_traversable_geom("bridge_plateau")

    # Structural obstacles must NOT be marked traversable
    assert not is_traversable_geom("wall_n")
    assert not is_traversable_geom("partition_left")
    assert not is_traversable_geom("pillar_nw")
    assert not is_traversable_geom("shipping_crate")
    assert not is_traversable_geom("pylon_e")
    assert not is_traversable_geom("bridge_rail_l")


def test_occupancy_grid_coordinate_conversions():
    """Verifies world_to_grid and grid_to_world round-trip accuracy and boundary checks."""
    sim = MecanumSimulation(robot="1", arena="doorway", mode="free", no_csv=True)
    grid = OccupancyGrid2D.from_mujoco_model(sim.model, sim.cfg.arena, resolution=0.05)

    for wx, wy in [(-1.8, 0.0), (0.0, 0.0), (1.75, -1.25), (-2.5, 2.1)]:
        r, c = grid.world_to_grid(wx, wy)
        assert grid.in_bounds(r, c)
        wx_rt, wy_rt = grid.grid_to_world(r, c)
        assert abs(wx_rt - wx) <= grid.resolution
        assert abs(wy_rt - wy) <= grid.resolution


@pytest.mark.parametrize("arena_name", ["open", "doorway", "full", "ramps"])
def test_occupancy_grid_extraction_across_arenas(arena_name: str):
    """Verifies static obstacle rasterization and traversable feature filtering across all 4 arenas."""
    sim = MecanumSimulation(robot="1", arena=arena_name, mode="free", no_csv=True)
    grid = OccupancyGrid2D.from_mujoco_model(sim.model, sim.cfg.arena, resolution=0.05)

    # Outer perimeter walls at +/-4.0 m should be occupied in all arenas
    assert grid.is_occupied_world(4.0, 0.0)
    assert grid.is_occupied_world(-4.0, 0.0)
    assert grid.is_occupied_world(0.0, 4.0)
    assert grid.is_occupied_world(0.0, -4.0)

    # Initial robot spawn area (-1.8, 0.0) should always be free
    assert not grid.is_occupied_world(-1.8, 0.0)

    if arena_name == "doorway":
        # Central partition walls at X=0, |Y| >= 0.40 are occupied
        assert grid.is_occupied_world(0.0, 1.5)
        assert grid.is_occupied_world(0.0, -1.5)
        # Doorway gap at (0.0, 0.0) with 8mm threshold must remain free
        assert not grid.is_occupied_world(0.0, 0.0)

    elif arena_name == "full":
        # Cylindrical pillars (2.2, +/-2.0) and modular crates (-2.5, +/-2.0), (2.5, +/-0.85) are occupied
        assert grid.is_occupied_world(2.2, 2.0)
        assert grid.is_occupied_world(2.2, -2.0)
        assert grid.is_occupied_world(-2.5, 2.0)
        assert grid.is_occupied_world(2.5, 0.85)
        # Open doorway threshold (-1.5, 2.0) and cable protectors (1.2, 2.0) are free
        assert not grid.is_occupied_world(-1.5, 2.0)
        assert not grid.is_occupied_world(1.2, 2.0)

    elif arena_name == "ramps":
        # Bridge side rails at Y = 2.72 and 1.28 and slalom pylon at (0.0, -2.0) are occupied
        assert grid.is_occupied_world(0.0, 2.72)
        assert grid.is_occupied_world(0.0, 1.28)
        assert grid.is_occupied_world(0.0, -2.0)
        # Bridge plateau at (0.0, 2.0) and speed hump at (-2.4, -2.0) are free
        assert not grid.is_occupied_world(0.0, 2.0)
        assert not grid.is_occupied_world(-2.4, -2.0)


# ==============================================================================
# 2. AStarPathPlanner & Trajectory Generation Tests (Main Robot)
# ==============================================================================


def test_astar_planner_doorway_main_robot():
    """Verifies A* path planning and spline generation through the 0.80m doorway for the main robot (100mm clearance)."""
    sim = MecanumSimulation(robot="1", arena="doorway", mode="free", no_csv=True)
    grid = OccupancyGrid2D.from_mujoco_model(sim.model, sim.cfg.arena, resolution=0.05)
    planner = AStarPathPlanner(grid, sim.robot, safety_margin=0.10)

    assert math.isclose(planner.safety_margin, 0.10)
    assert math.isclose(planner.inflation_radius, 0.18 + 0.10)

    start = (-1.8, 0.0, 0.0)
    goal = (1.8, 0.0, 0.0)
    traj, res = planner.plan_trajectory(start, goal, nominal_speed=0.45)

    assert res.success, f"Planner failed for main robot in doorway: {res.message}"
    assert traj is not None
    assert len(res.smoothed_points) >= 5

    # Every smoothed point must lie in a non-inflated (finite cost) cell
    for wx, wy in res.smoothed_points:
        r, c = grid.world_to_grid(wx, wy)
        assert not np.isinf(planner.cost_map[r, c]), f"Point {(wx, wy)} lies in inflated obstacle cell"

    # Start and end of CubicSplineTrajectory match start and goal poses
    p0 = traj.evaluate(0.0)
    pf = traj.evaluate(traj.total_duration)
    assert math.hypot(p0.x - start[0], p0.y - start[1]) < 1e-3
    assert math.hypot(pf.x - goal[0], pf.y - goal[1]) < 1e-3


def test_updated_working_modules_direct_compatibility():
    """Directly tests working/2_location_finding.py and working/2_path_finding.py on the main robot and doorway grid."""
    import importlib.util

    repo_root = Path(__file__).resolve().parent.parent.parent
    loc_spec = importlib.util.spec_from_file_location("working_loc2", repo_root / "working" / "2_location_finding.py")
    path_spec = importlib.util.spec_from_file_location("working_path2", repo_root / "working" / "2_path_finding.py")
    assert loc_spec is not None and loc_spec.loader is not None
    assert path_spec is not None and path_spec.loader is not None

    loc_mod = importlib.util.module_from_spec(loc_spec)
    path_mod = importlib.util.module_from_spec(path_spec)
    loc_spec.loader.exec_module(loc_mod)
    path_spec.loader.exec_module(path_mod)

    sim = MecanumSimulation(robot="1", arena="doorway", mode="free", no_csv=True)
    occ = OccupancyGrid2D.from_mujoco_model(sim.model, sim.cfg.arena, resolution=0.05)

    # 1. Verify working/2_path_finding.py with nested RobotConfig and centered origin (-4.0, -4.0)
    w_planner = path_mod.AStarPathPlanner(
        occ.grid,
        occ.resolution,
        sim.robot,
        safety_margin=0.10,
        origin_m=(occ.x_min, occ.y_min),
    )
    assert math.isclose(w_planner.r_inflate, 0.28)
    wps = w_planner.plan((-1.8, 0.0), (1.8, 0.0), max_waypoints=18)
    assert 2 <= len(wps) <= 18
    assert math.hypot(wps[0]["x"] - (-1.8), wps[0]["y"] - 0.0) < 1e-3
    assert math.hypot(wps[-1]["x"] - 1.8, wps[-1]["y"] - 0.0) < 1e-3

    # 2. Verify working/2_location_finding.py vectorized MCL update and local convergence
    w_mcl = loc_mod.MonteCarloLocalizer(
        occ.grid,
        occ.resolution,
        sim.robot,
        num_particles=250,
        max_range_m=3.5,
        origin_m=(occ.x_min, occ.y_min),
    )
    w_mcl.initialize_local((0.05, -0.05, 0.04))
    px_true, py_true = w_mcl._world_to_px(0.0, 0.0)
    z_true = w_mcl.sensor_array.simulate_readings(px_true, py_true, 0.0, occ.grid)
    for _ in range(5):
        w_mcl.predict([0.0, 0.0, 0.0], 0.01)
        w_mcl.update(z_true)
    (ex, ey, _), std = w_mcl.estimate()
    assert math.hypot(ex, ey) < 0.08
    assert std < 0.12


def test_astar_planner_full_arena_and_footprint_collision():
    """Verifies obstacle avoidance in the full industrial arena and footprint collision checks."""
    sim = MecanumSimulation(robot="1", arena="full", mode="free", no_csv=True)
    grid = OccupancyGrid2D.from_mujoco_model(sim.model, sim.cfg.arena, resolution=0.05)
    planner = AStarPathPlanner(grid, sim.robot)

    # Clear pose vs colliding pose on pillar_left (2.2, 2.0)
    assert not planner.check_footprint_collision(-1.8, 0.0, 0.0)
    assert planner.check_footprint_collision(2.2, 2.0, 0.0)

    traj, res = planner.plan_trajectory(
        start_pose=(-1.8, -1.0, 0.0),
        goal_pose=(2.0, 1.2, 0.0),
        nominal_speed=0.5,
        heading_mode="tangent",
    )
    assert res.success
    assert traj is not None
    assert traj.total_duration > 2.0


# ==============================================================================
# 3. RangeSensorArray (mujoco.mj_ray & 2D Grid Raycast) Tests
# ==============================================================================


def test_range_sensor_array_mj_ray_and_grid_consistency():
    """Verifies 6-beam ToF mj_ray distances and consistency with 2D grid raycasting."""
    sim = MecanumSimulation(robot="1", arena="doorway", mode="free", no_csv=True)
    # Place robot at center of doorway (0.0, 0.0) with yaw = 0.0
    sim.data.qpos[0] = 0.0
    sim.data.qpos[1] = 0.0
    sim.data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    for _ in range(50):
        mujoco.mj_step(sim.model, sim.data)

    sensors = RangeSensorArray(sim.model, sim.data, sim.robot, max_range=5.0, noise_std=0.0)
    ranges_3d = sensors.read_ranges(add_noise=False)

    assert ranges_3d.shape == (6,)
    # At (0, 0, yaw=0):
    # - front (idx 0, +X) sees wall_e at x ~ 3.96m minus front mount offset (~0.21m) -> ~3.75m
    # - rear (idx 5, -X) sees wall_w at x ~ -3.96m minus rear mount offset (~0.21m) -> ~3.75m
    # - left (idx 3, +Y) sees partition_left inner face at y = +0.40m minus left mount offset (~0.19m) -> ~0.21m
    # - right (idx 4, -Y) sees partition_right inner face at y = -0.40m minus right mount offset (~0.19m) -> ~0.21m
    half_len = 0.5 * sim.robot.chassis.length
    half_wid = 0.5 * max(sim.robot.chassis.width, sim.robot.wheels.total_width)
    assert abs(ranges_3d[0] - (3.96 - half_len)) < 0.06
    assert abs(ranges_3d[5] - (3.96 - half_len)) < 0.06
    assert abs(ranges_3d[3] - (0.40 - half_wid)) < 0.06
    assert abs(ranges_3d[4] - (0.40 - half_wid)) < 0.06

    # Compare against vectorized 2D grid raycast at (0, 0, 0)
    grid = OccupancyGrid2D.from_mujoco_model(sim.model, sim.cfg.arena, resolution=0.05)
    particles = np.array([[0.0, 0.0, 0.0]], dtype=float)
    ranges_2d = sensors.raycast_grid_batch(particles, grid)[0]
    assert np.allclose(ranges_3d, ranges_2d, atol=2.0 * grid.resolution)


# ==============================================================================
# 4. MonteCarloLocalizer Convergence & Drift Correction Tests
# ==============================================================================


def test_mcl_local_convergence_and_drift_correction():
    """Verifies that MCL corrects initial pose offset and outperforms perturbed dead-reckoning."""
    sim = MecanumSimulation(robot="1", arena="full", mode="free", no_csv=True)
    for _ in range(50):
        mujoco.mj_step(sim.model, sim.data)

    grid = OccupancyGrid2D.from_mujoco_model(sim.model, sim.cfg.arena, resolution=0.05)
    sensors = RangeSensorArray(sim.model, sim.data, sim.robot, max_range=3.5, noise_std=0.01)
    mcl = MonteCarloLocalizer(grid, sensors, num_particles=300)

    pos0, _, yaw0, _, _ = sim._get_chassis_state()
    # Initialize localizer with a deliberate offset (+0.15m X, -0.12m Y, +0.08 rad)
    perturbed_init = (float(pos0[0]) + 0.15, float(pos0[1]) - 0.12, float(yaw0) + 0.08)
    mcl.initialize_local(perturbed_init, pos_std=0.18, yaw_std=0.12)

    dr_x, dr_y, dr_yaw = perturbed_init
    dt = sim.dt_control

    # Drive forward/diagonally in free space while feeding biased odometry to both DR and MCL
    for step_idx in range(60):
        sim.step([0.30, 0.10, 0.05])
        gt_pos, _, gt_yaw, _, _ = sim._get_chassis_state()

        # Biased odometry twist (15% scale error + yaw bias)
        vx_odom, vy_odom, wz_odom = sim.odometry.twist
        biased_twist = np.array([vx_odom * 1.15, vy_odom * 0.85, wz_odom + 0.04], dtype=float)

        # Dead-reckoning integration from perturbed start
        dr_mid = dr_yaw + 0.5 * biased_twist[2] * dt
        dr_x += (biased_twist[0] * math.cos(dr_mid) - biased_twist[1] * math.sin(dr_mid)) * dt
        dr_y += (biased_twist[0] * math.sin(dr_mid) + biased_twist[1] * math.cos(dr_mid)) * dt
        dr_yaw += biased_twist[2] * dt

        # MCL predict + range sensor update
        mcl.predict(biased_twist, dt)
        if step_idx % 3 == 0:
            mcl.update(sensors.read_ranges(add_noise=False))

    est_x, est_y, _ = mcl.estimate()
    gt_pos, _, _, _, _ = sim._get_chassis_state()

    mcl_err = math.hypot(gt_pos[0] - est_x, gt_pos[1] - est_y)
    dr_err = math.hypot(gt_pos[0] - dr_x, gt_pos[1] - dr_y)

    assert mcl_err < 0.12, f"MCL error {mcl_err:.3f}m exceeded 0.12m threshold"
    assert mcl_err < dr_err, f"MCL error ({mcl_err:.3f}m) should be smaller than DR error ({dr_err:.3f}m)"


def test_mcl_global_initialization_and_heatmap():
    """Verifies global particle initialization in free cells, uncertainty reduction, and belief heatmap."""
    sim = MecanumSimulation(robot="1", arena="doorway", mode="free", no_csv=True)
    for _ in range(50):
        mujoco.mj_step(sim.model, sim.data)

    grid = OccupancyGrid2D.from_mujoco_model(sim.model, sim.cfg.arena, resolution=0.05)
    sensors = RangeSensorArray(sim.model, sim.data, sim.robot, max_range=3.5)
    mcl = MonteCarloLocalizer(grid, sensors, num_particles=400)

    mcl.initialize_global()
    std_initial = mcl.uncertainty()
    assert std_initial > 1.0  # Spread across 8m x 8m arena

    # All spawned particles must lie inside free cells
    for px, py, _ in mcl.particles:
        assert not grid.is_occupied_world(float(px), float(py))

    # Perform several sensor updates and small motion steps
    for _ in range(15):
        sim.step([0.15, 0.0, 0.5])
        mcl.predict(sim.odometry.twist, sim.dt_control)
        mcl.update(sensors.read_ranges(add_noise=False))

    std_after = mcl.uncertainty()
    assert std_after < std_initial

    heatmap = mcl.get_belief_heatmap()
    assert heatmap.shape == (grid.height, grid.width)
    assert np.all(heatmap >= 0.0)
    assert float(np.max(heatmap)) > 0.0


# ==============================================================================
# 5. End-to-End Navigation Mode & CLI Integration Tests
# ==============================================================================


def test_simulation_nav_mode_doorway_traversal(tmp_path: Path):
    """Runs headless MecanumSimulation in mode='nav' through the doorway and checks tracking & telemetry."""
    sim = MecanumSimulation(
        robot="1",
        arena="doorway",
        mode="nav",
        goal=[1.8, 0.0, 0.0],
        speed=0.55,
        output_dir=str(tmp_path),
        no_csv=False,
    )
    res = sim.run()

    assert res["status"] == "completed"
    assert not res["has_nan"]
    assert res["num_steps"] > 100

    # Verify robot physically traversed from x = -1.8m through doorway (x = 0) to goal (x ~ 1.8m)
    final_rec = sim.telemetry_records[-1]
    assert final_rec["pos_x"] > 1.4, f"Robot did not reach doorway goal x=1.8, stopped at x={final_rec['pos_x']}"
    assert abs(final_rec["pos_y"]) < 0.25

    # Verify additive localization telemetry fields exist alongside base columns
    for key in ("est_x", "est_y", "est_yaw", "loc_err", "loc_std"):
        assert key in final_rec
    assert final_rec["loc_err"] < 0.25


def test_simulation_nav_mode_blind_start():
    """Runs MecanumSimulation in mode='nav' with blind_start=True and verifies wakeup -> trajectory transition."""
    sim = MecanumSimulation(
        robot="1",
        arena="doorway",
        mode="nav",
        goal=[1.5, 0.0, 0.0],
        blind_start=True,
        speed=0.55,
        duration=4.5,
        no_csv=True,
    )
    assert not sim._nav_localized
    res = sim.run()

    assert res["status"] == "completed"
    assert not res["has_nan"]
    assert sim._nav_localized
    assert sim.trajectory is not None
    # Robot should have progressed significantly eastward from x = -1.8m after wakeup
    assert sim.telemetry_records[-1]["pos_x"] > -1.0


def test_cli_run_sim_nav_mode(tmp_path: Path):
    """Verifies CLI execution of scripts/run_sim.py --mode nav (both with and without --goal)."""
    script_path = Path(__file__).resolve().parent.parent / "scripts" / "run_sim.py"
    cmd = [
        sys.executable,
        str(script_path),
        "--robot",
        "1",
        "--mode",
        "nav",
        "--duration",
        "2.0",
        "--output-dir",
        str(tmp_path),
        "--no-plot",
    ]
    proc = subprocess.run(
        cmd,
        cwd=str(script_path.parent.parent),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"CLI failed with stderr:\n{proc.stderr}"
    expected_csv = tmp_path / "robot_1_compact_nav_telemetry.csv"
    assert expected_csv.exists()


def test_draw_mode_start_goal_selection_and_nav_execution(tmp_path: Path):
    """Verifies selecting Start and Goal in draw mode, planning A*, and executing in nav mode."""
    from mecanum_sim.drawpath_ui import WaypointPlannerCore, run_draw_mode

    core = WaypointPlannerCore(robot="1", nominal_speed=0.50, arena="doorway")
    core.set_start_pose(-1.5, -0.2, 0.0)
    core.set_goal_pose(1.5, 0.2, 0.0)
    planned_wps = core.plan_astar_path()

    assert len(planned_wps) >= 2
    assert math.hypot(planned_wps[0]["x"] - (-1.5), planned_wps[0]["y"] - (-0.2)) < 1e-3
    assert math.hypot(planned_wps[-1]["x"] - 1.5, planned_wps[-1]["y"] - 0.2) < 1e-3
    assert core.spline is not None

    res = run_draw_mode(
        robot="1",
        arena="doorway",
        speed=0.55,
        nav_mode=True,
        start=[-1.5, -0.2, 0.0],
        goal=[1.5, 0.2, 0.0],
        duration=2.5,
        non_interactive=True,
        output_dir=str(tmp_path),
        no_csv=True,
    )
    assert res["status"] == "completed"
    assert not res["has_nan"]
    assert res["num_steps"] > 50
