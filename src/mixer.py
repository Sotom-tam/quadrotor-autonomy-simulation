"""
mixer.py
--------
Converts desired total thrust and roll/pitch/yaw torques into motor speed
commands (squared speeds and rad/s) for the X-frame quadcopter.
"""

import math
from typing import Tuple
from params import QuadParams


def compute_control_terms_sq(
    thrust_total: float,
    tau_roll: float,
    tau_pitch: float,
    tau_yaw: float,
    p: QuadParams,
) -> Tuple[float, float, float, float]:
    """
    Convert physical commands (Thrust in N, Roll/Pitch/Yaw torques in N*m)
    into squared-speed mixer terms: (u_thrust, u_roll, u_pitch, u_yaw).
    """
    # Total thrust term (shared across all 4 motors)[cite: 1]
    u_thrust = thrust_total / (4.0 * p.kf)

    # Roll and pitch use lever arm 'd' and thrust coefficient 'kf'[cite: 1]
    u_roll = tau_roll / (4.0 * p.d * p.kf)
    u_pitch = tau_pitch / (4.0 * p.d * p.kf)

    # Yaw uses rotor drag torque coefficient 'km'[cite: 1]
    u_yaw = tau_yaw / (4.0 * p.km)

    return u_thrust, u_roll, u_pitch, u_yaw


def mixer_omega_sq(
    thrust_total: float,
    tau_roll: float,
    tau_pitch: float,
    tau_yaw: float,
    p: QuadParams,
) -> Tuple[float, float, float, float]:
    """
    Compute raw squared rotor speeds (omega_1^2, omega_2^2, omega_3^2, omega_4^2)
    in (rad/s)^2 before applying saturation/clamping.

    Mapping (matching Section 5C.3 of model2.md):
      w1_sq = u_thrust + u_roll - u_pitch - u_yaw  (Front-Left, CW)
      w2_sq = u_thrust - u_roll - u_pitch + u_yaw  (Front-Right, CCW)
      w3_sq = u_thrust - u_roll + u_pitch - u_yaw  (Back-Right, CW)
      w4_sq = u_thrust + u_roll + u_pitch + u_yaw  (Back-Left, CCW)
    """
    u_thrust, u_roll, u_pitch, u_yaw = compute_control_terms_sq(
        thrust_total=thrust_total,
        tau_roll=tau_roll,
        tau_pitch=tau_pitch,
        tau_yaw=tau_yaw,
        p=p,
    )

    w1_sq = u_thrust + u_roll - u_pitch - u_yaw
    w2_sq = u_thrust - u_roll - u_pitch + u_yaw
    w3_sq = u_thrust - u_roll + u_pitch - u_yaw
    w4_sq = u_thrust + u_roll + u_pitch + u_yaw

    return w1_sq, w2_sq, w3_sq, w4_sq


def omega_sq_to_speeds(
    w_sq: Tuple[float, float, float, float],
    clamp_non_negative: bool = True,
) -> Tuple[float, float, float, float]:
    """
    Convert a tuple of 4 squared rotor speeds ((rad/s)^2) into rotor speeds
    in rad/s by taking the square root of each value.
    """
    speeds = []
    for val in w_sq:
        # Prevent math.sqrt() from crashing if a value dips below zero
        safe_val = max(0.0, val) if clamp_non_negative else val
        speeds.append(math.sqrt(safe_val))

    return speeds[0], speeds[1], speeds[2], speeds[3]

def omega_to_esc_pwm(
    omega_rad_s: float,
    p: QuadParams,
    pwm_min: float = 1000.0,
    pwm_max: float = 2000.0,
) -> float:
    """
    Convert a rotor speed (rad/s) into an ESC pulse width in microseconds (1000-2000 us).
    0 rad/s -> pwm_min (1000 us); p.omega_max -> pwm_max (2000 us).
    """
    if p.omega_max <= 0:
        return pwm_min

    # Fraction of max speed, clamped between 0.0 and 1.0
    speed_ratio = max(0.0, min(1.0, omega_rad_s / p.omega_max))
    return pwm_min + speed_ratio * (pwm_max - pwm_min)