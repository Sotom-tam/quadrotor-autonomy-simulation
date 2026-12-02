"""
wind.py
-------
Reusable 3D wind representation (3-coordinate direction + magnitude in N),
disturbance torque calculation, and standalone/attachable 3D wind visuals.
"""

from dataclasses import dataclass
import math
from typing import Callable, List, Optional, Tuple
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.axes3d import Axes3D
from IPython.display import HTML


def normalize_direction_3d(direction: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """Normalize a 3D direction vector (dx, dy, dz) to unit length."""
    dx, dy, dz = (float(direction[0]), float(direction[1]), float(direction[2]))
    norm = math.sqrt(dx * dx + dy * dy + dz * dz)
    if norm == 0.0:
        raise ValueError("Wind direction vector (dx, dy, dz) cannot be all zeros (0, 0, 0).")
    return dx / norm, dy / norm, dz / norm


@dataclass
class WindModel:
    """
    Reusable wind specification:
      - magnitude_n: wind push magnitude in Newtons (N)
      - direction: 3D direction (dx, dy, dz)
      - start_time: when wind begins (s)
      - end_time: when wind ends (s)
      - lever_arm_m: moment arm (m) converting force (N) into torque (N*m)
    """
    magnitude_n: float = 0.0
    direction: Tuple[float, float, float] = (1.0, 0.0, 0.0)
    start_time: float = 2.0
    end_time: float = 3.5
    lever_arm_m: float = 0.08

    def unit_dir(self) -> Tuple[float, float, float]:
        return normalize_direction_3d(self.direction)

    def is_active(self, t: float) -> bool:
        return self.magnitude_n > 0.0 and (self.start_time <= t <= self.end_time)

    def torques_at(self, t: float) -> Tuple[float, float, float]:
        """Return `(dist_roll, dist_pitch, dist_yaw)` in N*m at time `t`."""
        if not self.is_active(t):
            return 0.0, 0.0, 0.0

        ux, uy, _ = self.unit_dir()
        torque_mag = self.magnitude_n * self.lever_arm_m
        dist_roll = uy * torque_mag
        dist_pitch = ux * torque_mag
        dist_yaw = 0.0
        return dist_roll, dist_pitch, dist_yaw


def _set_line_3d(line, pts: np.ndarray) -> None:
    line.set_data(pts[:, 0], pts[:, 1])
    line.set_3d_properties(pts[:, 2])


def create_wind_layer(
    ax: Axes3D,
    wind: WindModel,
    anchor_z: float = 1.5,
) -> Tuple[Callable[[float], str], List]:
    """
    Attach 3D wind arrow artists onto an existing 3D `ax` at `anchor_z`.
    Returns `(update_wind, wind_artists)`.
    """
    origins = np.array([
        [-0.35, -0.30, anchor_z - 0.25],
        [-0.35,  0.00, anchor_z],
        [-0.35,  0.30, anchor_z + 0.20],
    ])
    arrow_lines = [
        ax.plot([], [], [], lw=2.5, color="#3a86ff", marker=">", markevery=[1])[0]
        for _ in range(len(origins))
    ]

    def update_wind(t_now: float) -> str:
        if wind.is_active(t_now):
            ux, uy, uz = wind.unit_dir()
            length = min(0.35, max(0.08, wind.magnitude_n * 0.25))
            vec = np.array([ux * length, uy * length, uz * length])
            for k, origin in enumerate(origins):
                _set_line_3d(arrow_lines[k], np.vstack([origin, origin + vec]))
            return f"Wind {wind.magnitude_n:.2f}N dir=({ux:.2f},{uy:.2f},{uz:.2f})"

        for line in arrow_lines:
            _set_line_3d(line, np.empty((0, 3)))
        return "No Wind"

    return update_wind, arrow_lines


def windVisual(
    height: Optional[float] = None,
    direction: Tuple[float, float, float] = (1.0, 0.0, 0.0),
    magnitude_n: float = 1.0,
    duration: float = 3.0,
    dt: float = 0.02,
    interval_ms: int = 50,
) -> HTML:
    """
    Render just the 3D wind arrows at an optional drone `height` (m) and
    3D `direction=(dx, dy, dz)` so you can inspect the wind visual on its own.
    """
    z_level = 1.5 if height is None else float(height)
    if z_level <= 0.0:
        raise ValueError(f"Height must be > 0 m, got {z_level} m.")

    wind = WindModel(
        magnitude_n=float(magnitude_n),
        direction=direction,
        start_time=0.0,
        end_time=duration,
    )
    ux, uy, uz = wind.unit_dir()

    fig = plt.figure(figsize=(6, 5))
    ax = fig.add_subplot(111, projection="3d")

    gx, gy = np.meshgrid(np.linspace(-0.6, 0.6, 5), np.linspace(-0.6, 0.6, 5))
    ax.plot_surface(gx, gy, np.zeros_like(gx), alpha=0.12, color="#9ec9a0")
    ax.axhline(0)

    update_wind, wind_artists = create_wind_layer(ax=ax, wind=wind, anchor_z=z_level)
    label = ax.text2D(0.05, 0.92, "", transform=ax.transAxes)

    ax.set_xlim(-0.6, 0.6)
    ax.set_ylim(-0.6, 0.6)
    ax.set_zlim(0.0, max(2.2, z_level + 0.6))
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Altitude Z (m)")
    ax.set_title("Wind Vector Preview")

    num_frames = max(1, int(duration / dt))

    def step(frame_idx: int):
        t_now = frame_idx * dt
        info = update_wind(t_now)
        label.set_text(f"t={t_now:.2f}s | z={z_level:.2f}m | {info} (raw={direction})")
        return wind_artists + [label]

    anim = FuncAnimation(fig, step, frames=num_frames, interval=interval_ms, blit=False)
    plt.close(fig)
    return HTML(anim.to_jshtml())