"""
dynamics.py
-----------
Rigid-body translational and rotational dynamics for the F450 quadcopter.
"""

from dataclasses import dataclass
import math
from typing import Tuple

from params import QuadParams


@dataclass
class DroneState:
    z: float = 0.0
    vz: float = 0.0
    roll: float = 0.0
    roll_rate: float = 0.0
    pitch: float = 0.0
    pitch_rate: float = 0.0
    yaw: float = 0.0
    yaw_rate: float = 0.0
    x: float = 0.0
    y: float = 0.0
    vx: float = 0.0
    vy: float = 0.0


def step_dynamics(
    state: DroneState,
    thrust_total: float,
    tau_roll: float,
    tau_pitch: float,
    tau_yaw: float,
    dist_roll: float,
    dist_pitch: float,
    dist_yaw: float,
    p: QuadParams,
    dt: float,
    wind_force_xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> Tuple[DroneState, Tuple[float, float, float, float]]:
    """
    Advance `state` by `dt` seconds given net rotor thrust, control torques,
    external wind disturbance torques, and optional world wind forces (N).
    Returns `(new_state, (z_ddot, roll_ddot, pitch_ddot, yaw_ddot))`.
    """
    cos_r = math.cos(state.roll)
    sin_r = math.sin(state.roll)
    cos_p = math.cos(state.pitch)
    sin_p = math.sin(state.pitch)
    cos_y = math.cos(state.yaw)
    sin_y = math.sin(state.yaw)

    # Body-frame thrust tilt projected into world X, Y, Z accelerations
    # Using small/moderate tilt mapping consistent with roll/pitch angles
    ax_thrust = (thrust_total / p.m) * (cos_y * sin_p * cos_r + sin_y * sin_r)
    ay_thrust = (thrust_total / p.m) * (sin_y * sin_p * cos_r - cos_y * sin_r)
    z_ddot = ((thrust_total * cos_p * cos_r) / p.m) - p.g + (wind_force_xyz[2] / p.m)

    # Light linear air-drag damping so horizontal velocity settles realistically
    drag_coeff = 0.15
    x_ddot = ax_thrust + (wind_force_xyz[0] / p.m) - drag_coeff * state.vx
    y_ddot = ay_thrust + (wind_force_xyz[1] / p.m) - drag_coeff * state.vy

    roll_ddot = (tau_roll + dist_roll) / p.Ixx
    pitch_ddot = (tau_pitch + dist_pitch) / p.Iyy
    yaw_ddot = (tau_yaw + dist_yaw) / p.Izz

    vx = state.vx + x_ddot * dt
    vy = state.vy + y_ddot * dt
    x = state.x + vx * dt
    y = state.y + vy * dt

    vz = state.vz + z_ddot * dt
    z = state.z + vz * dt
    if z <= 0.0:
        z = 0.0
        if vz < 0.0:
            vz = 0.0

    roll_rate = state.roll_rate + roll_ddot * dt
    pitch_rate = state.pitch_rate + pitch_ddot * dt
    yaw_rate = state.yaw_rate + yaw_ddot * dt

    roll = state.roll + roll_rate * dt
    pitch = state.pitch + pitch_rate * dt
    yaw = state.yaw + yaw_rate * dt

    next_state = DroneState(
        z=z,
        vz=vz,
        roll=roll,
        roll_rate=roll_rate,
        pitch=pitch,
        pitch_rate=pitch_rate,
        yaw=yaw,
        yaw_rate=yaw_rate,
        x=x,
        y=y,
        vx=vx,
        vy=vy,
    )
    return next_state, (z_ddot, roll_ddot, pitch_ddot, yaw_ddot)