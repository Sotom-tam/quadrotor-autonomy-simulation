"""
controller.py
-------------
Stores PID tuning gains (`PIDGains`), computes tracking errors from
current (sensor/simulated) state vs. target state, and computes total
thrust `T` plus roll/pitch/yaw torques.
"""

from dataclasses import dataclass
import math
from typing import Tuple
from params import QuadParams


@dataclass
class PIDGains:
    """
    Holds proportional (kp), integral (ki), and derivative (kd) gains
    for one control axis. These are starting/assumed tuning values that
    you adjust during simulation tests.
    """
    kp: float
    ki: float
    kd: float


@dataclass
class ControllerGains:
    """Groups PID gains for altitude (z) and attitude (roll, pitch, yaw)."""
    altitude: PIDGains
    roll: PIDGains
    pitch: PIDGains
    yaw: PIDGains


def default_gains() -> ControllerGains:
    """
    Return initial baseline PID gains to start simulation testing.
    Tune these values after inspecting step-response plots.
    """
    return ControllerGains(
        altitude=PIDGains(kp=6.0, ki=1.0, kd=3.5),
        roll=PIDGains(kp=100.0, ki=0.2, kd=16),
        pitch=PIDGains(kp=100.0, ki=0.2, kd=16),
        yaw=PIDGains(kp=2.0, ki=0.1, kd=0.2),
    )


def compute_errors(
    target_z: float,
    current_z: float,
    target_roll: float,
    current_roll: float,
    target_pitch: float,
    current_pitch: float,
    target_yaw: float,
    current_yaw: float,
) -> Tuple[float, float, float, float]:
    """
    Compute errors (target - current) from whatever state source is passed in
    (simulated drone state in tests, or estimated sensor state in hardware).

    Returns:
        (z_err, roll_err, pitch_err, yaw_err)
    """
    # Positive z_err means the drone is below target altitude and needs lift
    z_err = target_z - current_z

    # Angle errors in radians
    roll_err = target_roll - current_roll
    pitch_err = target_pitch - current_pitch
    yaw_err = target_yaw - current_yaw

    return z_err, roll_err, pitch_err, yaw_err


def compute_total_thrust(
    z_err: float,
    z_int: float,
    z_deriv: float,
    current_roll: float,
    current_pitch: float,
    gains: PIDGains,
    p: QuadParams,
) -> float:
    """
    Compute total upward rotor thrust `T` (in Newtons) needed to track altitude
    while compensating for tilt (roll and pitch).

    Matches Section 5C.2 of model2.md:
      delta_Fz = kp * e_z + ki * int_e_z + kd * d_e_z
      T = (m * g + delta_Fz) / (cos(roll) * cos(pitch))
    """
    # Extra vertical force adjustment from altitude PID
    delta_fz = (
        (gains.kp * z_err)
        + (gains.ki * z_int)
        + (gains.kd * z_deriv)
    )

    # Guard against extreme tilt angles so cos() never hits zero in simulation
    cos_tilt = max(0.2, math.cos(current_roll) * math.cos(current_pitch))

    # Hover weight is p.m * p.g; add delta_fz and divide by cos_tilt
    thrust_total = (p.T_hover + delta_fz) / cos_tilt

    # Never allow negative total thrust
    return max(0.0, thrust_total)


def pid_axis_torque(
    error: float,
    integral_error: float,
    derivative_error: float,
    gains: PIDGains,
    inertia: float,
) -> float:
    """
    Compute rotational torque (N*m) for roll, pitch, or yaw from PID gains
    and that axis's moment of inertia.
    """
    angular_accel_cmd = (
        (gains.kp * error)
        + (gains.ki * integral_error)
        + (gains.kd * derivative_error)
    )
    return inertia * angular_accel_cmd


def compute_torques_from_errors(
    roll_err: float,
    roll_int: float,
    roll_deriv: float,
    pitch_err: float,
    pitch_int: float,
    pitch_deriv: float,
    yaw_err: float,
    yaw_int: float,
    yaw_deriv: float,
    all_gains: ControllerGains,
    p: QuadParams,
) -> Tuple[float, float, float]:
    """Compute (tau_roll, tau_pitch, tau_yaw) in N*m."""
    tau_roll = pid_axis_torque(roll_err, roll_int, roll_deriv, all_gains.roll, p.Ixx)
    tau_pitch = pid_axis_torque(pitch_err, pitch_int, pitch_deriv, all_gains.pitch, p.Iyy)
    tau_yaw = pid_axis_torque(yaw_err, yaw_int, yaw_deriv, all_gains.yaw, p.Izz)
    return tau_roll, tau_pitch, tau_yaw