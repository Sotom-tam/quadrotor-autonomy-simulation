"""
simulator.py
------------
Runs a time-stepped stabilization simulation for the F450 quadcopter:
  1. Armed idle on ground (insufficient thrust to lift off)
  2. Climb to target altitude and hold hover
  3. Wind disturbance test (e.g., gust pushing roll/pitch) & recovery

Logs time histories so you can inspect and plot results in Jupyter.
"""

from dataclasses import dataclass
import math
from typing import Dict, List
from params import QuadParams
from controller import (
    ControllerGains,
    compute_errors,
    compute_total_thrust,
    compute_torques_from_errors,
)
from mixer import mixer_omega_sq, omega_sq_to_speeds, omega_to_esc_pwm


@dataclass
class SimConfig:
    """Baseline simulation & scenario settings (easy to tweak in Jupyter)."""
    dt: float = 0.01                # Time step in seconds (100 Hz control loop)
    duration: float = 6.0           # Total simulation time (seconds)

    # Phase timings (seconds)
    liftoff_time: float = 3.0       # When drone starts climbing from idle to hover
    wind_start_time: float = 4.0    # When simulated wind gust begins
    wind_end_time: float = 5.2      # When simulated wind gust ends

    # Targets
    target_z_hover: float = 1.5     # Target hover altitude (m)
    target_roll_rad: float = 0.0    # Level roll target (rad)
    target_pitch_rad: float = 0.0   # Level pitch target (rad)
    target_yaw_rad: float = 0.0     # Heading target (rad)

    # Simulated external wind disturbance torques (N*m) applied to the body
    # e.g., a gust from bottom-left imparting positive roll & pitch disturbance
    wind_roll_torque: float = 0.25
    wind_pitch_torque: float = 0.20
    wind_yaw_torque: float = 0.0


def run_stabilization_sim(
    p: QuadParams,
    gains: ControllerGains,
    cfg: SimConfig,
) -> Dict[str, List]:
    """
    Step the drone dynamics forward from idle -> hover -> wind gust -> recovery.
    Returns a dictionary of time-series logs for plotting in Jupyter/matplotlib.
    """
    steps = int(cfg.duration / cfg.dt)

    # --- Initial Drone State (powered/armed on ground, not flying yet) ---
    z = 0.0
    vz = 0.0
    roll = 0.0
    roll_rate = 0.0
    pitch = 0.0
    pitch_rate = 0.0
    yaw = 0.0
    yaw_rate = 0.0

    # --- PID Integrator & Previous Error Memory ---
    z_int = 0.0
    roll_int = 0.0
    pitch_int = 0.0
    yaw_int = 0.0

    prev_z_err = 0.0
    prev_roll_err = 0.0
    prev_pitch_err = 0.0
    prev_yaw_err = 0.0

    # --- Logs for Plotting ---
    logs: Dict[str, List] = {
        "t": [],
        "z": [],
        "target_z": [],
        "roll_deg": [],
        "pitch_deg": [],
        "yaw_deg": [],
        "thrust": [],
        "w1": [],
        "w2": [],
        "w3": [],
        "w4": [],
        "pwm1": [],
        "pwm2": [],
        "pwm3": [],
        "pwm4": [],
    }

    for i in range(steps):
        t = i * cfg.dt

        # 1. Determine current phase & target altitude
        is_flying_phase = t >= cfg.liftoff_time
        target_z = cfg.target_z_hover if is_flying_phase else 0.0

        # 2. Compute errors from current state vs. target state
        z_err, roll_err, pitch_err, yaw_err = compute_errors(
            target_z=target_z,
            current_z=z,
            target_roll=cfg.target_roll_rad,
            current_roll=roll,
            target_pitch=cfg.target_pitch_rad,
            current_pitch=pitch,
            target_yaw=cfg.target_yaw_rad,
            current_yaw=yaw,
        )

        # Update integrals and derivatives
        z_int += z_err * cfg.dt
        roll_int += roll_err * cfg.dt
        pitch_int += pitch_err * cfg.dt
        yaw_int += yaw_err * cfg.dt

        z_deriv = (z_err - prev_z_err) / cfg.dt
        roll_deriv = (roll_err - prev_roll_err) / cfg.dt
        pitch_deriv = (pitch_err - prev_pitch_err) / cfg.dt
        yaw_deriv = (yaw_err - prev_yaw_err) / cfg.dt

        prev_z_err = z_err
        prev_roll_err = roll_err
        prev_pitch_err = pitch_err
        prev_yaw_err = yaw_err

        # 3. Controller commands: total thrust T and roll/pitch/yaw torques
        if not is_flying_phase:
            # Armed idle on ground: small non-lifting rotor speed (omega_min)
            w1 = w2 = w3 = w4 = p.omega_min
            thrust_total = p.num_rotors * p.kf * (p.omega_min ** 2)
            tau_roll = tau_pitch = tau_yaw = 0.0
        else:
            thrust_total = compute_total_thrust(
                z_err=z_err,
                z_int=z_int,
                z_deriv=z_deriv,
                current_roll=roll,
                current_pitch=pitch,
                gains=gains.altitude,
                p=p,
            )
            tau_roll, tau_pitch, tau_yaw = compute_torques_from_errors(
                roll_err=roll_err,
                roll_int=roll_int,
                roll_deriv=roll_deriv,
                pitch_err=pitch_err,
                pitch_int=pitch_int,
                pitch_deriv=pitch_deriv,
                yaw_err=yaw_err,
                yaw_int=yaw_int,
                yaw_deriv=yaw_deriv,
                all_gains=gains,
                p=p,
            )

            # 4. Mix into rotor speeds (and clamp to physical [omega_min, omega_max])
            w_sq = mixer_omega_sq(thrust_total, tau_roll, tau_pitch, tau_yaw, p)
            raw_speeds = omega_sq_to_speeds(w_sq)
            w1, w2, w3, w4 = [
                max(p.omega_min, min(p.omega_max, w)) for w in raw_speeds
            ]

            # Recompute actual upward lift from clamped rotor speeds
            actual_rotor_thrusts = [p.kf * (w ** 2) for w in (w1, w2, w3, w4)]
            thrust_total = sum(actual_rotor_thrusts)

        # 5. External wind disturbance torque during [wind_start_time, wind_end_time]
        in_wind = cfg.wind_start_time <= t <= cfg.wind_end_time
        dist_roll = cfg.wind_roll_torque if in_wind else 0.0
        dist_pitch = cfg.wind_pitch_torque if in_wind else 0.0
        dist_yaw = cfg.wind_yaw_torque if in_wind else 0.0

        # 6. Plant dynamics: linear z & rotational (roll, pitch, yaw) accelerations
        cos_tilt = math.cos(roll) * math.cos(pitch)
        z_ddot = ((thrust_total * cos_tilt) / p.m) - p.g

        roll_ddot = (tau_roll + dist_roll) / p.Ixx
        pitch_ddot = (tau_pitch + dist_pitch) / p.Iyy
        yaw_ddot = (tau_yaw + dist_yaw) / p.Izz

        # Integrate velocities & positions/angles (Euler step)
        vz += z_ddot * cfg.dt
        z += vz * cfg.dt

        # Ground contact constraint: cannot fall below z = 0
        if z <= 0.0:
            z = 0.0
            if vz < 0.0:
                vz = 0.0

        roll_rate += roll_ddot * cfg.dt
        pitch_rate += pitch_ddot * cfg.dt
        yaw_rate += yaw_ddot * cfg.dt

        roll += roll_rate * cfg.dt
        pitch += pitch_rate * cfg.dt
        yaw += yaw_rate * cfg.dt

        # 7. Log values for this time step
        pwms = [omega_to_esc_pwm(w, p) for w in (w1, w2, w3, w4)]
        logs["t"].append(t)
        logs["z"].append(z)
        logs["target_z"].append(target_z)
        logs["roll_deg"].append(math.degrees(roll))
        logs["pitch_deg"].append(math.degrees(pitch))
        logs["yaw_deg"].append(math.degrees(yaw))
        logs["thrust"].append(thrust_total)
        logs["w1"].append(w1)
        logs["w2"].append(w2)
        logs["w3"].append(w3)
        logs["w4"].append(w4)
        logs["pwm1"].append(pwms[0])
        logs["pwm2"].append(pwms[1])
        logs["pwm3"].append(pwms[2])
        logs["pwm4"].append(pwms[3])

    return logs