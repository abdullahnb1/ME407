"""Interactive 2D top-down path planner and headless WaypointPlannerCore."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple, Union

import numpy as np

try:
    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
except Exception:
    matplotlib = None
    plt = None
    Circle = None
    Rectangle = None

from mecanum_sim.config import load_config, RobotConfig
from mecanum_sim.trajectory import (
    CubicSplineTrajectory,
    create_trajectory,
    get_preset_waypoints,
    load_waypoints_json,
    save_waypoints_json,
)


class WaypointPlannerCore:
    """Pure mathematical waypoint planning, spline fitting, and file I/O core (zero GUI dependency)."""

    def __init__(
        self,
        robot: str = "1",
        nominal_speed: float = 0.40,
        arena: str = "auto",
        payload_mass: float = 0.0,
    ):
        self.arena = str(arena)
        self.payload_mass = max(0.0, float(payload_mass))
        self.cfg = load_config(
            robot=robot,
            arena=self.arena if self.arena != "auto" else "open",
            payload_mass=self.payload_mass,
        )
        self.robot = self.cfg.robot
        self.nominal_speed = float(nominal_speed)
        self.waypoints: List[Dict[str, float]] = [
            {"x": 0.0, "y": 0.0, "theta": 0.0}
        ]
        self.spline: Optional[CubicSplineTrajectory] = None

    def select_robot(self, robot: str) -> RobotConfig:
        """Switches active robot profile and updates footprint dimensions."""
        self.cfg = load_config(
            robot=robot,
            arena=self.arena if self.arena != "auto" else "open",
            payload_mass=self.payload_mass,
        )
        self.robot = self.cfg.robot
        return self.robot

    def set_arena(self, arena: str) -> str:
        self.arena = str(arena)
        return self.arena

    def set_payload(self, payload: float) -> float:
        self.payload_mass = max(0.0, float(payload))
        return self.payload_mass

    def set_speed(self, speed: float) -> float:
        self.nominal_speed = max(0.05, float(speed))
        return self.nominal_speed

    def add_waypoint(self, x: float, y: float, theta: float = 0.0) -> None:
        """Appends a new 2D waypoint."""
        self.waypoints.append({
            "x": round(float(x), 4),
            "y": round(float(y), 4),
            "theta": round(float(theta), 4),
        })
        self.spline = None

    def remove_last_waypoint(self) -> Optional[Dict[str, float]]:
        """Removes the most recent waypoint (if more than initial point remains)."""
        if len(self.waypoints) > 1:
            removed = self.waypoints.pop()
            self.spline = None
            return removed
        return None

    def clear_waypoints(self, start_pos: Tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
        """Clears all waypoints and resets start point."""
        self.waypoints = [
            {"x": float(start_pos[0]), "y": float(start_pos[1]), "theta": float(start_pos[2])}
        ]
        self.spline = None

    def set_start_pose(self, x: float, y: float, theta: float = 0.0) -> Dict[str, float]:
        """Sets or updates the starting pose (waypoints[0])."""
        wp = {"x": round(float(x), 4), "y": round(float(y), 4), "theta": round(float(theta), 4)}
        if not self.waypoints:
            self.waypoints = [wp]
        else:
            self.waypoints[0] = wp
        self.spline = None
        return wp

    def set_goal_pose(self, x: float, y: float, theta: float = 0.0) -> Dict[str, float]:
        """Sets or updates the target goal pose (waypoints[-1])."""
        wp = {"x": round(float(x), 4), "y": round(float(y), 4), "theta": round(float(theta), 4)}
        if not self.waypoints:
            self.waypoints = [{"x": -1.8, "y": 0.0, "theta": 0.0}, wp]
        elif len(self.waypoints) == 1:
            self.waypoints.append(wp)
        else:
            self.waypoints = [self.waypoints[0], wp]
        self.spline = None
        return wp

    def plan_astar_path(self) -> List[Dict[str, float]]:
        """Plans a collision-free A* + B-spline path between waypoints[0] (Start) and waypoints[-1] (Goal)."""
        if len(self.waypoints) < 2:
            raise ValueError("Both Start and Goal waypoints are required to plan an A* path.")

        from mecanum_sim.path_planner import AStarPathPlanner, OccupancyGrid2D
        from mecanum_sim.simulation import MecanumSimulation

        resolved_arena = self.arena if self.arena != "auto" else "full"
        temp_sim = MecanumSimulation(
            robot=self.robot.name,
            arena=resolved_arena,
            mode="free",
            no_csv=True,
        )
        occ = OccupancyGrid2D.from_mujoco_model(temp_sim.model, temp_sim.cfg.arena, resolution=0.05)
        planner = AStarPathPlanner(occ, self.robot, safety_margin=0.10)

        wp0 = self.waypoints[0]
        wp_goal = self.waypoints[-1]
        start_pose = (float(wp0["x"]), float(wp0["y"]), float(wp0.get("theta", 0.0)))
        goal_pose = (float(wp_goal["x"]), float(wp_goal["y"]), float(wp_goal.get("theta", 0.0)))

        res = planner.plan(start_pose, goal_pose, heading_mode="holonomic")
        self.waypoints = res.waypoints
        self.generate_spline()
        return self.waypoints

    def load_preset(self, preset_name: str) -> List[Dict[str, float]]:
        """Loads canonical preset waypoints."""
        self.waypoints = get_preset_waypoints(preset_name)
        self.spline = None
        return self.waypoints

    def generate_spline(self) -> CubicSplineTrajectory:
        """Fits a smooth cubic spline through the current waypoint set."""
        if len(self.waypoints) < 2:
            raise ValueError("At least 2 waypoints are required to fit a spline trajectory.")
        self.spline = CubicSplineTrajectory(
            waypoints=self.waypoints,
            nominal_speed=self.nominal_speed,
            settle_time=1.0,
        )
        return self.spline

    def save_to_json(self, file_path: Union[str, Path]) -> Path:
        """Exports waypoints and nominal speed to JSON."""
        save_waypoints_json(self.waypoints, file_path, nominal_speed=self.nominal_speed)
        return Path(file_path)

    def load_from_json(self, file_path: Union[str, Path]) -> List[Dict[str, float]]:
        """Imports waypoints and nominal speed from JSON."""
        wps, spd = load_waypoints_json(file_path)
        self.waypoints = wps
        self.nominal_speed = spd
        self.spline = None
        return self.waypoints

    def get_robot_footprint_polygon(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0) -> np.ndarray:
        """Transforms 2D footprint polygon into arena frame for visualization."""
        base_poly = np.array(self.robot.nav2_footprint, dtype=float)  # N x 2
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        rot_mat = np.array([[cos_t, -sin_t], [sin_t, cos_t]])
        transformed = (base_poly @ rot_mat.T) + np.array([x, y])
        return transformed


class DrawPathApp:
    """Interactive 2D top-down path planning UI in Tkinter + Matplotlib."""

    def __init__(
        self,
        robot: str = "1",
        preset: Optional[str] = None,
        waypoints_file: Optional[str] = None,
        speed: float = 0.40,
        arena: str = "auto",
        payload_mass: float = 0.0,
        on_execute_callback: Optional[Any] = None,
        nav_mode: bool = False,
        initial_start: Optional[List[float]] = None,
        initial_goal: Optional[List[float]] = None,
    ):
        self.nav_mode = bool(nav_mode)
        self.core = WaypointPlannerCore(
            robot=robot,
            nominal_speed=speed,
            arena=arena,
            payload_mass=payload_mass,
        )
        self.on_execute = on_execute_callback
        self.execution_requested = False
        self.execution_params: Dict[str, Any] = {}
        self._awaiting_start_after_reset = False

        if waypoints_file:
            self.core.load_from_json(waypoints_file)
        elif preset:
            self.core.load_preset(preset)
        elif self.nav_mode or initial_start is not None or initial_goal is not None:
            sx = float(initial_start[0]) if initial_start and len(initial_start) >= 2 else -1.8
            sy = float(initial_start[1]) if initial_start and len(initial_start) >= 2 else 0.0
            syaw = float(initial_start[2]) if initial_start and len(initial_start) >= 3 else 0.0
            resolved_a = arena.lower() if arena.lower() != "auto" else "full"
            default_gx, default_gy = (1.8, 0.0) if resolved_a == "doorway" else (2.0, 1.2)
            gx = float(initial_goal[0]) if initial_goal and len(initial_goal) >= 2 else default_gx
            gy = float(initial_goal[1]) if initial_goal and len(initial_goal) >= 2 else default_gy
            gyaw = float(initial_goal[2]) if initial_goal and len(initial_goal) >= 3 else 0.0
            self.core.set_start_pose(sx, sy, syaw)
            self.core.set_goal_pose(gx, gy, gyaw)
            try:
                self.core.plan_astar_path()
            except Exception:
                pass

        self._init_gui()

    def _init_gui(self) -> None:
        try:
            global plt, matplotlib
            import tkinter as tk
            from tkinter import ttk, messagebox, filedialog
            import matplotlib
            matplotlib.use("TkAgg")
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
            import matplotlib.pyplot as plt

            self.tk = tk
            self.ttk = ttk
            self.messagebox = messagebox
            self.filedialog = filedialog

            self.root = tk.Tk()
            self.root.title("Mecanum AMR: Interactive 2D Path Planner")
            self.root.geometry("1024x720")

            # Main layout: Left canvas, Right control panel
            main_frame = ttk.Frame(self.root)
            main_frame.pack(fill=tk.BOTH, expand=True)

            # Matplotlib Figure
            self.fig, self.ax = plt.subplots(figsize=(6.5, 6.5))
            self.canvas = FigureCanvasTkAgg(self.fig, master=main_frame)
            self.canvas.get_tk_widget().pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

            # Connect mouse click events
            self.canvas.mpl_connect("button_press_event", self._on_canvas_click)

            # Control Panel (Right)
            ctrl_frame = ttk.LabelFrame(main_frame, text="Controls & Presets", padding=10)
            ctrl_frame.pack(side=tk.RIGHT, fill=tk.Y, padx=10, pady=10)

            # 1. Arena Selector (Top of controls & presets)
            ttk.Label(ctrl_frame, text="Select Arena:").pack(anchor=tk.W, pady=(0, 2))
            self.arena_var = tk.StringVar(value=self.core.arena)
            arena_cb = ttk.Combobox(
                ctrl_frame,
                textvariable=self.arena_var,
                values=["auto", "full", "doorway", "open", "ramps"],
                state="readonly",
            )
            arena_cb.pack(fill=tk.X, pady=(0, 10))
            arena_cb.bind("<<ComboboxSelected>>", self._on_arena_changed)

            # 2. Robot Selector
            ttk.Label(ctrl_frame, text="Select Robot Profile:").pack(anchor=tk.W, pady=(0, 2))
            self.robot_var = tk.StringVar(value=self.core.robot.name)
            robot_cb = ttk.Combobox(
                ctrl_frame,
                textvariable=self.robot_var,
                values=["robot_1_compact", "robot_2_heavy", "robot_3_custom"],
                state="readonly",
            )
            robot_cb.pack(fill=tk.X, pady=(0, 10))
            robot_cb.bind("<<ComboboxSelected>>", self._on_robot_changed)

            # 3. Preset Selector
            ttk.Label(ctrl_frame, text="Load Trajectory Preset:").pack(anchor=tk.W, pady=(0, 2))
            self.preset_var = tk.StringVar(value="Select preset...")
            preset_cb = ttk.Combobox(
                ctrl_frame,
                textvariable=self.preset_var,
                values=[
                    "forward_reverse_stress",
                    "pure_lateral_crabbing",
                    "diagonal_slalom",
                    "zero_radius_pirouette",
                    "omni_square",
                    "cloverleaf_spline",
                    "figure8_continuous",
                    "doorway_and_threshold",
                    "liquid_payload_gentle",
                    "obstacle_avoidance_corridor",
                ],
                state="readonly",
            )
            preset_cb.pack(fill=tk.X, pady=(0, 10))
            preset_cb.bind("<<ComboboxSelected>>", self._on_preset_selected)

            # 4. Cruising Speed Slider
            self.speed_lbl = ttk.Label(ctrl_frame, text=f"Nominal Speed: {self.core.nominal_speed:.2f} m/s")
            self.speed_lbl.pack(anchor=tk.W, pady=(0, 2))
            self.speed_var = tk.DoubleVar(value=self.core.nominal_speed)
            speed_scale = ttk.Scale(
                ctrl_frame,
                from_=0.10,
                to=2.00,
                variable=self.speed_var,
                command=self._on_speed_changed,
            )
            speed_scale.pack(fill=tk.X, pady=(0, 10))

            # 5. Payload Mass Slider
            self.payload_lbl = ttk.Label(ctrl_frame, text=f"Payload Mass: {self.core.payload_mass:.1f} kg")
            self.payload_lbl.pack(anchor=tk.W, pady=(0, 2))
            self.payload_var = tk.DoubleVar(value=self.core.payload_mass)
            payload_scale = ttk.Scale(
                ctrl_frame,
                from_=0.0,
                to=50.0,
                variable=self.payload_var,
                command=self._on_payload_changed,
            )
            payload_scale.pack(fill=tk.X, pady=(0, 8))

            # 6. Canvas Click Action Selector (for Start / Goal / Waypoint selection)
            ttk.Label(ctrl_frame, text="Left-Click Mode:").pack(anchor=tk.W, pady=(0, 2))
            default_click_mode = "Set Goal + Auto A*" if self.nav_mode else "Add Waypoint"
            self.click_mode_var = tk.StringVar(value=default_click_mode)
            click_cb = ttk.Combobox(
                ctrl_frame,
                textvariable=self.click_mode_var,
                values=["Set Goal + Auto A*", "Set Start Pose", "Add Waypoint"],
                state="readonly",
            )
            click_cb.pack(fill=tk.X, pady=(0, 8))

            # Buttons
            ttk.Button(ctrl_frame, text="Plan A* (Start -> Goal)", command=self._plan_astar_btn).pack(fill=tk.X, pady=3)
            ttk.Button(ctrl_frame, text="Generate Spline", command=self._generate_spline_btn).pack(fill=tk.X, pady=3)
            ttk.Button(ctrl_frame, text="Save JSON", command=self._save_json_btn).pack(fill=tk.X, pady=3)
            ttk.Button(ctrl_frame, text="Load JSON", command=self._load_json_btn).pack(fill=tk.X, pady=3)
            ttk.Button(ctrl_frame, text="Reset Canvas", command=self._reset_btn).pack(fill=tk.X, pady=3)

            ttk.Separator(ctrl_frame, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=8)

            exec_nav_btn = ttk.Button(ctrl_frame, text="EXECUTE NAV (A* + MCL)", command=self._execute_nav_btn)
            exec_nav_btn.pack(fill=tk.X, pady=4)

            exec_btn = ttk.Button(ctrl_frame, text="EXECUTE PATH", command=self._execute_btn)
            exec_btn.pack(fill=tk.X, pady=4)

            self.status_lbl = ttk.Label(
                ctrl_frame,
                text="LClick: Set Goal/WP | Shift+LClick: Set Start | RClick: Undo",
                wraplength=165,
            )
            self.status_lbl.pack(fill=tk.X, pady=(8, 0))

            self.root.protocol("WM_DELETE_WINDOW", self._close_window)

            self._draw_canvas()
        except Exception as e:
            print(f"[!] Warning: GUI initialization failed (headless environment): {e}")

    def _draw_canvas(self) -> None:
        """Renders arena obstacles, doorways, thresholds, waypoints, and spline."""
        self.ax.clear()
        self.ax.set_xlim(-4.2, 4.2)
        self.ax.set_ylim(-4.2, 4.2)
        self.ax.set_aspect("equal")
        self.ax.grid(True, linestyle="--", alpha=0.5)
        self.ax.set_title(f"Top-Down Arena [{self.core.arena}]: {self.core.robot.name}")
        self.ax.set_xlabel("X (m) [Forward]")
        self.ax.set_ylabel("Y (m) [Left]")

        # 1. Perimeter Walls (8x8m) - in all arenas
        self.ax.plot([-4, 4, 4, -4, -4], [-4, -4, 4, 4, -4], "k-", linewidth=2.5, label="Arena Walls")

        arena = self.core.arena.lower()
        # 2. Partition Wall with 800mm doorway at X=0 (doorway, full, and auto)
        if arena in ("doorway", "full", "auto"):
            self.ax.plot([0, 0], [0.4, 4.0], "gray", linewidth=3.5)
            self.ax.plot([0, 0], [-4.0, -0.4], "gray", linewidth=3.5)
            # 8mm Doorway Threshold
            self.ax.plot([0, 0], [-0.4, 0.4], "orange", linewidth=4.0, label="8mm Doorway Threshold")

        # 3. 5mm Open Threshold, Pillars, and Crates (full and auto)
        if arena in ("full", "auto"):
            # 5mm Open Threshold at (-1.5, 2.0)
            self.ax.plot([-1.5, -1.5], [1.5, 2.5], color="darkorange", linewidth=3.0, linestyle=":", label="5mm Threshold")

            # Pillars at (2.2, +-2.0)
            for py in [2.0, -2.0]:
                pillar = Circle((2.2, py), 0.15, color="teal", alpha=0.6) if Circle else plt.Circle((2.2, py), 0.15, color="teal", alpha=0.6)
                self.ax.add_patch(pillar)

            # Crates
            crates = [(-2.5, 2.0), (-2.5, -2.0), (2.5, 0.85), (2.5, -0.85)]
            for cx, cy in crates:
                crate = Rectangle((cx - 0.15, cy - 0.15), 0.30, 0.30, color="saddlebrown", alpha=0.5) if Rectangle else plt.Rectangle((cx - 0.15, cy - 0.15), 0.30, 0.30, color="saddlebrown", alpha=0.5)
                self.ax.add_patch(crate)

        elif arena == "ramps":
            # North Lane: Bridge & Dual Ramps (Y in [1.3, 2.7], centered at Y = 2.0m, width 1.4m)
            # Climb ramp: X in [-2.4, -0.8]
            climb = Rectangle((-2.4, 1.3), 1.6, 1.4, color="slategray", alpha=0.5, label="Climb Ramp (~3°)") if Rectangle else None
            plateau = Rectangle((-0.8, 1.3), 1.6, 1.4, color="darkslateblue", alpha=0.6, label="Bridge Plateau (80mm)") if Rectangle else None
            desc = Rectangle((0.8, 1.3), 1.6, 1.4, color="slategray", alpha=0.5, label="Descent Ramp (~3°)") if Rectangle else None
            for p_patch in [climb, plateau, desc]:
                if p_patch:
                    self.ax.add_patch(p_patch)

            # Plateau Safety Guardrails
            self.ax.plot([-0.8, 0.8], [2.72, 2.72], color="gold", linewidth=3.0, label="Bridge Rails")
            self.ax.plot([-0.8, 0.8], [1.28, 1.28], color="gold", linewidth=3.0)

            # South Lane: Slalom Pylons, Speed Tables, Rumble Strips, Camber Wedge (Y centered at -2.0m)
            for px in [-1.0, 0.0, 1.0]:
                pyl = Circle((px, -2.0), 0.12, color="teal", alpha=0.7) if Circle else None
                if pyl:
                    self.ax.add_patch(pyl)
            ht_w = Rectangle((-2.75, -2.6), 0.7, 1.2, color="darkorange", alpha=0.4, label="Speed Tables") if Rectangle else None
            ht_e = Rectangle((2.05, -2.6), 0.7, 1.2, color="darkorange", alpha=0.4) if Rectangle else None
            if ht_w:
                self.ax.add_patch(ht_w)
            if ht_e:
                self.ax.add_patch(ht_e)

            for rx in [-0.50, -0.25]:
                self.ax.plot([rx, rx], [-2.6, -1.4], color="crimson", linewidth=2.0)
            wedge_patch = Rectangle((0.3, -2.5), 1.4, 1.0, color="purple", alpha=0.35, label="Banked Camber (3.4°)") if Rectangle else None
            if wedge_patch:
                self.ax.add_patch(wedge_patch)

            # Center Runway indicator (Y in [-1.0, 1.0])
            self.ax.plot([-4.0, 4.0], [1.0, 1.0], "gray", linestyle=":", alpha=0.4)
            self.ax.plot([-4.0, 4.0], [-1.0, -1.0], "gray", linestyle=":", alpha=0.4)

        # 4. Origin Marker
        self.ax.plot(0, 0, "go", markersize=8, label="Origin (0,0)")

        # 5. Draw Waypoints, Start, and Goal
        if self.core.waypoints:
            xs = [wp["x"] for wp in self.core.waypoints]
            ys = [wp["y"] for wp in self.core.waypoints]
            self.ax.plot(xs, ys, "b--o", markersize=5, label="Waypoints")

            # Highlight Start (green star) and Goal (magenta star)
            self.ax.plot(xs[0], ys[0], marker="*", color="lime", markeredgecolor="black", markersize=14, zorder=6, label="Start")
            if len(xs) >= 2:
                self.ax.plot(xs[-1], ys[-1], marker="*", color="magenta", markeredgecolor="black", markersize=14, zorder=6, label="Goal")

            # Draw Robot Footprint at initial waypoint
            poly = self.core.get_robot_footprint_polygon(xs[0], ys[0], self.core.waypoints[0].get("theta", 0.0))
            poly_closed = np.vstack([poly, poly[0]])
            self.ax.plot(poly_closed[:, 0], poly_closed[:, 1], "g-", linewidth=2.0, label="Robot Footprint")

        # 6. Draw Spline if generated
        if self.core.spline is not None:
            ts = np.linspace(0.0, self.core.spline.total_duration, 200)
            spline_pts = [self.core.spline.evaluate(t) for t in ts]
            s_xs = [p.x for p in spline_pts]
            s_ys = [p.y for p in spline_pts]
            self.ax.plot(s_xs, s_ys, "r-", linewidth=2.0, label="Fitted Spline")

        self.ax.legend(loc="upper right", fontsize=8)
        self.canvas.draw()

    def _on_canvas_click(self, event: Any) -> None:
        if event.inaxes != self.ax or event.xdata is None or event.ydata is None:
            return
        x_click = float(event.xdata)
        y_click = float(event.ydata)
        key = str(getattr(event, "key", "") or "").lower()
        click_mode = self.click_mode_var.get() if hasattr(self, "click_mode_var") else "Add Waypoint"

        # Shift+Left-Click, Middle-Click, or "Set Start Pose" mode sets the Start position
        if event.button == 2 or (event.button == 1 and ("shift" in key or click_mode == "Set Start Pose" or self._awaiting_start_after_reset)):
            goal_backup = dict(self.core.waypoints[-1]) if len(self.core.waypoints) >= 2 else None
            self.core.set_start_pose(x_click, y_click, 0.0)
            if self._awaiting_start_after_reset:
                self._awaiting_start_after_reset = False
                self.status_lbl.config(text=f"Start set: ({x_click:.2f}, {y_click:.2f}). Now click Goal.")
            else:
                if goal_backup is not None and click_mode == "Set Goal + Auto A*":
                    self.core.set_goal_pose(goal_backup["x"], goal_backup["y"], goal_backup.get("theta", 0.0))
                    try:
                        self.core.plan_astar_path()
                    except Exception:
                        pass
                self.status_lbl.config(text=f"Start set: ({x_click:.2f}, {y_click:.2f})")
            self._draw_canvas()
        elif event.button == 1:
            if click_mode == "Set Goal + Auto A*":
                self.core.set_goal_pose(x_click, y_click, 0.0)
                try:
                    self.core.plan_astar_path()
                    self.status_lbl.config(
                        text=f"Goal: ({x_click:.2f}, {y_click:.2f}) | A* Planned ({len(self.core.waypoints)} WPs)"
                    )
                except Exception as e:
                    self.status_lbl.config(text=f"Goal set ({x_click:.2f}, {y_click:.2f}): {e}")
            else:
                self.core.add_waypoint(x_click, y_click)
                self.status_lbl.config(text=f"Added WP: ({x_click:.2f}, {y_click:.2f})")
            self._draw_canvas()
        elif event.button == 3:  # Right Click: Remove WP
            rem = self.core.remove_last_waypoint()
            if rem:
                self.status_lbl.config(text=f"Removed WP: ({rem['x']:.2f}, {rem['y']:.2f})")
            self._draw_canvas()

    def _plan_astar_btn(self) -> None:
        try:
            self.core.plan_astar_path()
            self.status_lbl.config(
                text=f"A* Path Planned! ({len(self.core.waypoints)} WPs, {self.core.spline.total_duration:.1f}s)"
            )
            self._draw_canvas()
        except Exception as e:
            self.messagebox.showerror("A* Planner Error", str(e))

    def _on_arena_changed(self, event: Any) -> None:
        self.core.set_arena(self.arena_var.get())
        self._draw_canvas()

    def _on_speed_changed(self, val: Any) -> None:
        spd = float(val)
        self.core.set_speed(spd)
        self.speed_lbl.config(text=f"Nominal Speed: {spd:.2f} m/s")

    def _on_payload_changed(self, val: Any) -> None:
        pl = round(float(val), 1)
        self.core.set_payload(pl)
        self.payload_lbl.config(text=f"Payload Mass: {pl:.1f} kg")

    def _on_robot_changed(self, event: Any) -> None:
        r_name = self.robot_var.get()
        self.core.select_robot(r_name)
        self._draw_canvas()

    def _on_preset_selected(self, event: Any) -> None:
        p_name = self.preset_var.get()
        self.core.load_preset(p_name)
        self.core.generate_spline()
        self._draw_canvas()

    def _generate_spline_btn(self) -> None:
        try:
            self.core.generate_spline()
            self.status_lbl.config(text=f"Spline generated! Dur: {self.core.spline.total_duration:.1f}s")
            self._draw_canvas()
        except Exception as e:
            self.messagebox.showerror("Spline Error", str(e))

    def _save_json_btn(self) -> None:
        f = self.filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("JSON Files", "*.json")])
        if f:
            self.core.save_to_json(f)
            self.status_lbl.config(text=f"Saved path to {Path(f).name}")

    def _load_json_btn(self) -> None:
        f = self.filedialog.askopenfilename(filetypes=[("JSON Files", "*.json")])
        if f:
            self.core.load_from_json(f)
            self.speed_var.set(self.core.nominal_speed)
            self.speed_lbl.config(text=f"Nominal Speed: {self.core.nominal_speed:.2f} m/s")
            self.core.generate_spline()
            self._draw_canvas()

    def _reset_btn(self) -> None:
        default_start = (-1.8, 0.0, 0.0) if self.nav_mode else (0.0, 0.0, 0.0)
        self.core.clear_waypoints(start_pos=default_start)
        self._awaiting_start_after_reset = True
        self.status_lbl.config(text="Canvas reset: 1st LClick sets Start, 2nd LClick sets Goal/WP.")
        self._draw_canvas()

    def _close_window(self) -> None:
        try:
            if hasattr(self, "root") and self.root:
                self.root.quit()
                self.root.destroy()
                self.root = None
        except Exception:
            pass

    def _execute_nav_btn(self) -> None:
        try:
            if len(self.core.waypoints) < 2:
                self.messagebox.showwarning(
                    "Navigation Warning",
                    "Both Start and Goal are required.\nClick on the canvas to set Start and Goal.",
                )
                return
            wp0 = self.core.waypoints[0]
            wp_end = self.core.waypoints[-1]
            start_pose = [float(wp0["x"]), float(wp0["y"]), float(wp0.get("theta", 0.0))]
            goal_pose = [float(wp_end["x"]), float(wp_end["y"]), float(wp_end.get("theta", 0.0))]
            self.execution_params = {
                "exec_mode": "nav",
                "robot": self.robot_var.get(),
                "arena": self.arena_var.get(),
                "start": start_pose,
                "goal": goal_pose,
                "waypoints": [dict(wp) for wp in self.core.waypoints],
                "speed": float(self.core.nominal_speed),
                "payload_mass": float(self.core.payload_mass),
            }
            self.execution_requested = True
            if self.on_execute:
                self.on_execute(self.core.waypoints, self.core.nominal_speed)
            self._close_window()
        except Exception as e:
            self.messagebox.showerror("Navigation Execution Error", str(e))

    def _execute_btn(self) -> None:
        try:
            if len(self.core.waypoints) < 2:
                self.messagebox.showwarning(
                    "Execution Warning",
                    "At least 2 waypoints are required to execute a path.\nLeft-click on the arena canvas to add waypoints.",
                )
                return
            if self.core.spline is None:
                self.core.generate_spline()
            wp0 = self.core.waypoints[0]
            wp_end = self.core.waypoints[-1]
            self.execution_params = {
                "exec_mode": "path",
                "robot": self.robot_var.get(),
                "arena": self.arena_var.get(),
                "start": [float(wp0["x"]), float(wp0["y"]), float(wp0.get("theta", 0.0))],
                "goal": [float(wp_end["x"]), float(wp_end["y"]), float(wp_end.get("theta", 0.0))],
                "waypoints": [dict(wp) for wp in self.core.waypoints],
                "speed": float(self.core.nominal_speed),
                "payload_mass": float(self.core.payload_mass),
            }
            self.execution_requested = True
            if self.on_execute:
                self.on_execute(self.core.waypoints, self.core.nominal_speed)
            self._close_window()
        except Exception as e:
            self.messagebox.showerror("Execution Error", str(e))

    def start(self) -> None:
        if hasattr(self, "root") and self.root:
            self.root.mainloop()


def run_draw_mode(
    robot: str = "1",
    preset: Optional[str] = None,
    waypoints_file: Optional[str] = None,
    speed: float = 0.40,
    arena: str = "auto",
    payload_mass: float = 0.0,
    non_interactive: bool = False,
    output_dir: str = "results",
    nav_mode: bool = False,
    start: Optional[List[float]] = None,
    goal: Optional[List[float]] = None,
    **sim_kwargs: Any,
) -> Dict[str, Any]:
    """Runs draw mode interactively or executes headlessly when non_interactive=True."""
    from mecanum_sim.simulation import MecanumSimulation

    core = WaypointPlannerCore(
        robot=robot,
        nominal_speed=speed,
        arena=arena,
        payload_mass=payload_mass,
    )
    if waypoints_file:
        core.load_from_json(waypoints_file)
    elif preset:
        core.load_preset(preset)
    elif start is not None or goal is not None or nav_mode:
        sx = float(start[0]) if start and len(start) >= 2 else -1.8
        sy = float(start[1]) if start and len(start) >= 2 else 0.0
        syaw = float(start[2]) if start and len(start) >= 3 else 0.0
        resolved_a = arena.lower() if arena.lower() != "auto" else "full"
        default_gx, default_gy = (1.8, 0.0) if resolved_a == "doorway" else (2.0, 1.2)
        gx = float(goal[0]) if goal and len(goal) >= 2 else default_gx
        gy = float(goal[1]) if goal and len(goal) >= 2 else default_gy
        gyaw = float(goal[2]) if goal and len(goal) >= 3 else 0.0
        core.set_start_pose(sx, sy, syaw)
        core.set_goal_pose(gx, gy, gyaw)
        if nav_mode:
            core.plan_astar_path()
    elif non_interactive:
        # Default doorway preset if none specified in non-interactive mode
        core.load_preset("doorway_and_threshold")

    if len(core.waypoints) >= 2 and core.spline is None:
        core.generate_spline()

    if non_interactive:
        target_mode = "nav" if nav_mode else "path"
        wp0 = core.waypoints[0]
        wp_end = core.waypoints[-1]
        print(f"[Draw Mode] Running non-interactively ({target_mode}) with {len(core.waypoints)} waypoints...")
        sim = MecanumSimulation(
            robot=robot,
            arena=arena,
            mode=target_mode,
            preset=preset if (preset and not nav_mode) else None,
            waypoints=core.waypoints if preset is None else None,
            start=[wp0["x"], wp0["y"], wp0.get("theta", 0.0)] if nav_mode else start,
            goal=[wp_end["x"], wp_end["y"], wp_end.get("theta", 0.0)] if nav_mode else goal,
            speed=speed,
            payload_mass=payload_mass,
            output_dir=output_dir,
            gui=False,
            **sim_kwargs,
        )
        return sim.run()

    # Launch GUI
    app = DrawPathApp(
        robot=robot,
        preset=preset,
        waypoints_file=waypoints_file,
        speed=speed,
        arena=arena,
        payload_mass=payload_mass,
        nav_mode=nav_mode,
        initial_start=start,
        initial_goal=goal,
    )
    app.start()

    if app.execution_requested:
        p = app.execution_params
        target_mode = p.get("exec_mode", "nav" if nav_mode else "path")
        print(
            f"[Draw Mode] Executing {target_mode.upper()} with {len(p['waypoints'])} waypoints in arena '{p['arena']}' "
            f"(robot: {p['robot']}, start: {p.get('start')}, goal: {p.get('goal')}, speed: {p['speed']:.2f} m/s)..."
        )
        sim = MecanumSimulation(
            robot=p["robot"],
            arena=p["arena"],
            mode=target_mode,
            preset=None,
            waypoints=p["waypoints"],
            start=p.get("start"),
            goal=p.get("goal"),
            speed=p["speed"],
            payload_mass=p["payload_mass"],
            output_dir=output_dir,
            gui=True,
            **sim_kwargs,
        )
        return sim.run()

    return {}

