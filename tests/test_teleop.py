"""Tests verifying headless teleoperation controller, driving modes, and key state transitions."""

from __future__ import annotations

import numpy as np
import pytest

from mecanum_sim.config import load_config
from mecanum_sim.viewer_gui import FreeTeleopController


def test_teleop_initial_state_and_mode_toggle():
    """Verifies default DIRECT mode and edge-triggered mode toggle to CRUISE and back."""
    cfg = load_config(robot="1")
    teleop = FreeTeleopController(cfg.robot)

    assert teleop.mode == "DIRECT"
    assert teleop.cmd_vx == 0.0
    assert teleop.cmd_vy == 0.0
    assert teleop.cmd_wz == 0.0

    # Press 'M' to toggle mode
    teleop.handle_key_down("m")
    assert teleop.mode == "CRUISE"

    teleop.handle_key_down("m")
    assert teleop.mode == "DIRECT"


def test_direct_drive_acceleration_and_release_decay():
    """Verifies that in Direct mode holding keys accelerates, and releasing decays smoothly to zero."""
    cfg = load_config(robot="1")
    teleop = FreeTeleopController(cfg.robot)
    dt = 0.05

    # Hold 'up' key for 1 second (20 steps)
    teleop.handle_key_down("up")
    for _ in range(20):
        twist = teleop.update(dt)

    assert twist[0] > 0.4
    assert twist[1] == 0.0
    assert twist[2] == 0.0

    # Release 'up' key
    teleop.handle_key_up("up")
    # Step until decayed
    for _ in range(30):
        twist = teleop.update(dt)

    assert twist[0] < 0.05
    for _ in range(20):
        twist = teleop.update(dt)
    assert twist[0] == 0.0


def test_cruise_mode_latching():
    """Verifies that in Cruise mode, releasing keys maintains/latches the current setpoint."""
    cfg = load_config(robot="1")
    teleop = FreeTeleopController(cfg.robot)
    teleop.toggle_mode()  # Switch to CRUISE
    dt = 0.05

    teleop.handle_key_down("up")
    for _ in range(10):
        teleop.update(dt)
    v_latched = teleop.cmd_vx
    assert v_latched > 0.2

    # Release 'up' key: in CRUISE, velocity must remain latched
    teleop.handle_key_up("up")
    for _ in range(20):
        twist = teleop.update(dt)

    assert np.isclose(twist[0], v_latched)


def test_emergency_brake_and_camera_cycle():
    """Verifies instant velocity zeroing via emergency brake keys ('b', 'x') and camera cycling."""
    cfg = load_config(robot="1")
    teleop = FreeTeleopController(cfg.robot)

    teleop.cmd_vx = 0.6
    teleop.cmd_vy = -0.4
    teleop.cmd_wz = 1.0

    # Press 'B' for brake
    teleop.handle_key_down("b")
    assert teleop.cmd_vx == 0.0
    assert teleop.cmd_vy == 0.0
    assert teleop.cmd_wz == 0.0

    # Camera cycling
    cam0 = teleop.active_camera_idx
    teleop.handle_key_down("v")
    assert teleop.active_camera_idx == (cam0 + 1) % 3

