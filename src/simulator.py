"""
simulator.py
------------
Runs a time-stepped 6-DOF simulation for the F450 quadcopter:
  1. Armed idle on ground
  2. Climb to target altitude and hold hover
  3. Optional outer-loop waypoint following + wind disturbance & recovery
"""

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple

from params import QuadParams
from controller import (
    ControllerGains,
    compute_errors,
    compute_total_thrust,
    compute_torques_from_errors,
)
from mixer import mixer_omega_sq, omega_sq_to_speeds, omega_to_esc_pwm
from wind import WindModel
from dynamics import DroneState, step_dynamics
from guidance import (
    PathFollowerConfig,
    compute_desired_tilt,
    print_mission_brief,
    select_waypoint,
)


@dataclass
class SimConfig:
    """Baseline simulation & scenario settings (easy to tweak in Jupyter)."""
    dt: float = 0.01                # Time step in seconds (100 Hz control loop)
    duration: float = 6.0           # Total simulation time (seconds)

    # Phase timings (seconds)
    liftoff_time: float = 2.0       # When drone starts climbing from idle to hover
    wind_start_time: float = 4.0    # Fallback wind start time if `wind` is None
    wind_end_time: float = 5.2      # Fallback wind end time if `wind` is None

    # Targets
    target_z_hover: float = 1.5     # Target hover altitude (m)
    target_roll_rad: float = 0.0    # Level roll target (rad)
    target_pitch_rad: float = 0.0   # Level pitch target (rad)
    target_yaw_rad: float = 0.0     # Heading target (rad)

    # Fallback wind disturbance torques (N*m) used when `wind` is not passed
    wind_roll_torque: float = 0.25
    wind_pitch_torque: float = 0.20
    wind_yaw_torque: float = 0.0


def run_stabilization_sim(
    p: QuadParams,
    gains: ControllerGains,
    cfg: SimConfig,
    wind: Optional[WindModel] = None,
    waypoints_xy: Optional[Sequence[Tuple[float, float]]] = None,
    path_cfg: Optional[PathFollowerConfig] = None,
    route_label: str = "Muri Okunola -> Civic Towers",
) -> Dict[str, List]:
    """
    Step the drone dynamics forward across climb, hover, optional waypoint
    following, and wind disturbance/recovery. Returns time-series logs.
    """
    steps = max(1, int(cfg.duration / cfg.dt))
    follower_cfg = path_cfg if path_cfg is not None else PathFollowerConfig()

    if waypoints_xy:
        print_mission_brief(waypoints_xy, follower_cfg.cruise_speed_mps, label=route_label)

    state = DroneState()
    wp_index = 0
    prev_vx_err = 0.0

    # --- PID Integrator & Previous Error Memory ---
    z_int = 0.0
    roll_int = 0.0
    pitch_int = 0.0
    yaw_int = 0.0

    prev_z_err = 0.0
    prev_roll_err = 0.0
    prev_pitch_err = 0.0
    prev_yaw_err = 0.0

    logs: Dict[str, List] = {
        "t": [],
        "x": [],
        "y": [],
        "z": [],
        "target_x": [],
        "target_y": [],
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

        is_flying_phase = t >= cfg.liftoff_time
        target_z = cfg.target_z_hover if is_flying_phase else 0.0

        # Outer loop: waypoint selection -> desired roll & pitch tilt
        cmd_roll = cfg.target_roll_rad
        cmd_pitch = cfg.target_pitch_rad
        tx, ty = state.x, state.y

        if waypoints_xy:
            (tx, ty), wp_index = select_waypoint(
                x=state.x,
                y=state.y,
                waypoints_xy=waypoints_xy,
                wp_index=wp_index,
                radius_m=follower_cfg.waypoint_radius_m,
            )
            if is_flying_phase:
                cmd_roll, cmd_pitch, prev_vx_err = compute_desired_tilt(
                    x=state.x,
                    y=state.y,
                    vx=state.vx,
                    vy=state.vy,
                    yaw_rad=state.yaw,
                    target_x=tx,
                    target_y=ty,
                    p=p,
                    cfg=follower_cfg,
                    prev_vx_err=prev_vx_err,
                    dt=cfg.dt,
                )

        # 2. Compute errors from current state vs. target state
        z_err, roll_err, pitch_err, yaw_err = compute_errors(
            target_z=target_z,
            current_z=state.z,
            target_roll=cmd_roll,
            current_roll=state.roll,
            target_pitch=cmd_pitch,
            current_pitch=state.pitch,
            target_yaw=cfg.target_yaw_rad,
            current_yaw=state.yaw,
        )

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
            w1 = w2 = w3 = w4 = p.omega_min
            thrust_total = p.num_rotors * p.kf * (p.omega_min ** 2)
            tau_roll = tau_pitch = tau_yaw = 0.0
        else:
            thrust_total = compute_total_thrust(
                z_err=z_err,
                z_int=z_int,
                z_deriv=z_deriv,
                current_roll=state.roll,
                current_pitch=state.pitch,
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

            w_sq = mixer_omega_sq(thrust_total, tau_roll, tau_pitch, tau_yaw, p)
            raw_speeds = omega_sq_to_speeds(w_sq)
            w1, w2, w3, w4 = [
                max(p.omega_min, min(p.omega_max, w)) for w in raw_speeds
            ]
            thrust_total = sum(p.kf * (w ** 2) for w in (w1, w2, w3, w4))

        # 4. External wind disturbance torque & optional world wind force
        wind_force = (0.0, 0.0, 0.0)
        if wind is not None:
            dist_roll, dist_pitch, dist_yaw = wind.torques_at(t)
            if wind.is_active(t):
                ux, uy, uz = wind.unit_dir()
                wind_force = (
                    ux * wind.magnitude_n,
                    uy * wind.magnitude_n,
                    uz * wind.magnitude_n,
                )
        else:
            in_wind = cfg.wind_start_time <= t <= cfg.wind_end_time
            dist_roll = cfg.wind_roll_torque if in_wind else 0.0
            dist_pitch = cfg.wind_pitch_torque if in_wind else 0.0
            dist_yaw = cfg.wind_yaw_torque if in_wind else 0.0

        # 5. Advance rigid-body dynamics
        state, _ = step_dynamics(
            state=state,
            thrust_total=thrust_total,
            tau_roll=tau_roll,
            tau_pitch=tau_pitch,
            tau_yaw=tau_yaw,
            dist_roll=dist_roll,
            dist_pitch=dist_pitch,
            dist_yaw=dist_yaw,
            p=p,
            dt=cfg.dt,
            wind_force_xyz=wind_force,
        )

        # 6. Log values
        pwms = [omega_to_esc_pwm(w, p) for w in (w1, w2, w3, w4)]
        logs["t"].append(t)
        logs["x"].append(state.x)
        logs["y"].append(state.y)
        logs["z"].append(state.z)
        logs["target_x"].append(tx)
        logs["target_y"].append(ty)
        logs["target_z"].append(target_z)
        logs["roll_deg"].append(math.degrees(state.roll))
        logs["pitch_deg"].append(math.degrees(state.pitch))
        logs["yaw_deg"].append(math.degrees(state.yaw))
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