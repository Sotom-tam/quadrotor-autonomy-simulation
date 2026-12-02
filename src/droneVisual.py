"""
droneVisual.py
--------------
Builds the 3D F450 X-frame drone visual and provides `droneVisual(height=...)`
to render the drone climbing to an optional height (checked against `QuadParams`)
and hovering on its own.
"""

import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.axes3d import Axes3D
from IPython.display import HTML

from params import QuadParams
from controller import default_gains
from simulator import SimConfig, run_stabilization_sim


DEFAULT_HOVER_HEIGHT_M = 1.5
MAX_SIM_CEILING_M = 10.0  # Sensible indoor/lab test ceiling check alongside QuadParams


def resolve_valid_height(height: Optional[float], p: QuadParams) -> float:
    """
    Validate optional `height` (m) against drone physical limits in `QuadParams`.
    Uses `DEFAULT_HOVER_HEIGHT_M` when `height` is None.
    """
    if height is None:
        return DEFAULT_HOVER_HEIGHT_M

    if height <= 0.0:
        raise ValueError(f"Target height must be > 0 m, got {height} m.")

    if p.twr <= 1.0:
        raise ValueError(f"Drone TWR ({p.twr:.2f}) is <= 1.0; cannot climb.")

    if height > MAX_SIM_CEILING_M:
        raise ValueError(
            f"Requested height ({height} m) exceeds test ceiling ({MAX_SIM_CEILING_M} m) "
            f"for F450 (mass={p.m} kg, max_thrust={p.T_total_max:.1f} N)."
        )

    return float(height)


def _circle_points(cx: float, cy: float, radius: float, num_pts: int = 28, z: float = 0.0) -> np.ndarray:
    angles = np.linspace(0.0, 2.0 * np.pi, num_pts)
    xs = cx + radius * np.cos(angles)
    ys = cy + radius * np.sin(angles)
    zs = np.full(num_pts, z)
    return np.column_stack([xs, ys, zs])


def _rotate_points(points: np.ndarray, roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    r, pt, yw = map(math.radians, (roll_deg, pitch_deg, yaw_deg))

    rx = np.array([
        [1.0, 0.0, 0.0],
        [0.0, math.cos(r), -math.sin(r)],
        [0.0, math.sin(r),  math.cos(r)],
    ])
    ry = np.array([
        [ math.cos(pt), 0.0, math.sin(pt)],
        [0.0, 1.0, 0.0],
        [-math.sin(pt), 0.0, math.cos(pt)],
    ])
    rz = np.array([
        [math.cos(yw), -math.sin(yw), 0.0],
        [math.sin(yw),  math.cos(yw), 0.0],
        [0.0, 0.0, 1.0],
    ])

    return points @ (rz @ ry @ rx).T


def _set_line_3d(line, pts: np.ndarray) -> None:
    line.set_data(pts[:, 0], pts[:, 1])
    line.set_3d_properties(pts[:, 2])


def _compute_xy_bounds(
    logs: Dict[str, List],
    waypoints_xy: Optional[Sequence[Tuple[float, float]]],
    min_half_span: float,
) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    xs = list(logs.get("x", [0.0])) or [0.0]
    ys = list(logs.get("y", [0.0])) or [0.0]
    if waypoints_xy:
        xs.extend(pt[0] for pt in waypoints_xy)
        ys.extend(pt[1] for pt in waypoints_xy)

    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)

    x_center = 0.5 * (x_min + x_max)
    y_center = 0.5 * (y_min + y_max)
    half_span = max(
        min_half_span,
        0.5 * (x_max - x_min) * 1.15 + 10.0,
        0.5 * (y_max - y_min) * 1.15 + 10.0,
    )
    return (x_center - half_span, x_center + half_span), (y_center - half_span, y_center + half_span)


def create_drone_layer(
    p: QuadParams,
    logs: Dict[str, List],
    indices: List[int],
    z_max_hint: Optional[float] = None,
    waypoints_xy: Optional[Sequence[Tuple[float, float]]] = None,
    top_down: bool = False,
) -> Tuple[plt.Figure, Axes3D, Callable[[int, int, str], List]]:
    """
    Create the 3D scene and X-frame drone artists.
    Returns `(fig, ax, update_drone)`.
    """
    arm_len = p.L
    angles_deg = [45.0, 135.0, 225.0, 315.0]
    rotor_centers = np.array([
        [arm_len * math.cos(math.radians(a)), arm_len * math.sin(math.radians(a)), 0.0]
        for a in angles_deg
    ])

    rotor_radius = 0.4 * arm_len
    hub_pts = _circle_points(0.0, 0.0, 0.22 * arm_len)
    eye_pts = np.array([
        [0.18 * arm_len,  0.11 * arm_len, 0.07 * arm_len],
        [0.18 * arm_len, -0.11 * arm_len, 0.07 * arm_len],
    ])

    fig = plt.figure(figsize=(7.5, 6.5))
    ax = fig.add_subplot(111, projection="3d")

    base_bound = max(0.5, arm_len * 2.4)
    (x_lo, x_hi), (y_lo, y_hi) = _compute_xy_bounds(logs, waypoints_xy, min_half_span=base_bound)

    gx, gy = np.meshgrid(np.linspace(x_lo, x_hi, 5), np.linspace(y_lo, y_hi, 5))
    ax.plot_surface(gx, gy, np.zeros_like(gx), alpha=0.10, color="#9ec9a0")

    # Planned route overlay + start/end markers (if waypoints are provided)
    if waypoints_xy and len(waypoints_xy) >= 2:
        wxs = [pt[0] for pt in waypoints_xy]
        wys = [pt[1] for pt in waypoints_xy]
        route_z = logs["target_z"][-1] if logs.get("target_z") else DEFAULT_HOVER_HEIGHT_M
        wzs = [route_z] * len(waypoints_xy)
        ax.plot(wxs, wys, wzs, ls="--", lw=1.8, color="#e76f51", alpha=0.85, label="Planned Route")
        ax.scatter([wxs[0]], [wys[0]], [route_z], c="#264653", s=45, label="Start")
        ax.scatter([wxs[-1]], [wys[-1]], [route_z], c="#e9c46a", edgecolors="black", s=65, label="Goal")

    # Flown trajectory trail updated each frame
    trail_line, = ax.plot([], [], [], lw=2.2, color="#2a9d8f", alpha=0.9)

    rotor_colors = ["#ff9f43", "#2ec4b6", "#2ec4b6", "#ff9f43"]
    arms = [ax.plot([], [], [], lw=6, color="#4a4a4a", solid_capstyle="round")[0] for _ in range(4)]
    rings = [ax.plot([], [], [], lw=2.5, color=c)[0] for c in rotor_colors]
    blades = [ax.plot([], [], [], lw=2, color=c)[0] for c in rotor_colors]
    hub_line, = ax.plot([], [], [], lw=5, color="#ff7aa2")
    eye_line, = ax.plot([], [], [], ls="", marker="o", ms=8, mfc="white", mec="black")
    shadow_dot, = ax.plot([], [], [], ls="", marker="o", ms=22, color="black", alpha=0.12)
    status_text = ax.text2D(0.05, 0.92, "", transform=ax.transAxes)

    logged_max_z = max(logs["z"]) if logs.get("z") else DEFAULT_HOVER_HEIGHT_M
    top_z = max(2.2, logged_max_z + 0.5, z_max_hint if z_max_hint is not None else 0.0)

    ax.set_xlim(x_lo, x_hi)
    ax.set_ylim(y_lo, y_hi)
    ax.set_zlim(0.0, top_z)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Altitude Z (m)")
    ax.set_title("DJI F450 Quadcopter")

    if top_down:
        ax.view_init(elev=90, azim=-90)
        ax.set_zticks([])

    x_log = logs.get("x")
    y_log = logs.get("y")

    def update_drone(frame_idx: int, log_idx: int, status_note: str = "") -> List:
        t_now = logs["t"][log_idx]
        x_now = x_log[log_idx] if x_log is not None else 0.0
        y_now = y_log[log_idx] if y_log is not None else 0.0
        z_now = logs["z"][log_idx]
        roll_now = logs["roll_deg"][log_idx]
        pitch_now = logs["pitch_deg"][log_idx]
        yaw_now = logs["yaw_deg"][log_idx]

        def to_world(pts: np.ndarray) -> np.ndarray:
            rotated = _rotate_points(pts, roll_now, pitch_now, yaw_now)
            rotated[:, 0] += x_now
            rotated[:, 1] += y_now
            rotated[:, 2] += z_now
            return rotated

        for j in range(4):
            cx, cy, _ = rotor_centers[j]
            _set_line_3d(arms[j], to_world(np.array([[0.0, 0.0, 0.0], rotor_centers[j]])))
            _set_line_3d(rings[j], to_world(_circle_points(cx, cy, rotor_radius)))

            spin_angle = frame_idx * 0.9 * (1.0 if j in (0, 2) else -1.0)
            blade_offset = rotor_radius * np.array([math.cos(spin_angle), math.sin(spin_angle), 0.0])
            _set_line_3d(blades[j], to_world(np.array([rotor_centers[j] - blade_offset, rotor_centers[j] + blade_offset])))

        _set_line_3d(hub_line, to_world(hub_pts))
        _set_line_3d(eye_line, to_world(eye_pts))

        center_world = to_world(np.zeros((1, 3)))
        shadow_dot.set_data(center_world[:, 0], center_world[:, 1])
        shadow_dot.set_3d_properties([0.0])

        if x_log is not None and y_log is not None:
            hist_slice = indices[: frame_idx + 1]
            trail_line.set_data([x_log[k] for k in hist_slice], [y_log[k] for k in hist_slice])
            trail_line.set_3d_properties([logs["z"][k] for k in hist_slice])

        extra = f" | {status_note}" if status_note else ""
        status_text.set_text(
            f"t={t_now:.2f}s | pos=({x_now:.1f},{y_now:.1f},{z_now:.2f})m | "
            f"roll={roll_now:.1f}° | pitch={pitch_now:.1f}°{extra}"
        )

        return arms + rings + blades + [hub_line, eye_line, shadow_dot, trail_line, status_text]

    return fig, ax, update_drone


def droneVisual(
    height: Optional[float] = None,
    p: Optional[QuadParams] = None,
    liftoff_time: float = 0.8,
    duration: float = 5.0,
    dt: float = 0.01,
    stride: int = 6,
    interval_ms: int = 40,
) -> HTML:
    """
    Render the drone alone lifting off to an optional `height` (m) and hovering.
    If `height` is None, uses `DEFAULT_HOVER_HEIGHT_M`.
    """
    params = QuadParams() if p is None else p
    target_h = resolve_valid_height(height, params)

    cfg = SimConfig(
        dt=dt,
        duration=duration,
        liftoff_time=liftoff_time,
        target_z_hover=target_h,
        wind_roll_torque=0.0,
        wind_pitch_torque=0.0,
        wind_yaw_torque=0.0,
    )
    logs = run_stabilization_sim(params, default_gains(), cfg)

    indices = list(range(0, len(logs["t"]), max(1, stride)))
    fig, _, update_drone = create_drone_layer(params, logs, indices, z_max_hint=target_h + 0.5)

    def step(frame_idx: int):
        log_idx = indices[frame_idx]
        return update_drone(frame_idx, log_idx, status_note=f"Hover target={target_h:.2f}m")

    anim = FuncAnimation(fig, step, frames=len(indices), interval=interval_ms, blit=False)
    plt.close(fig)
    return HTML(anim.to_jshtml())