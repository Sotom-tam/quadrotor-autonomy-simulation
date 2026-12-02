"""
renderer.py
-----------
Merges the drone visual layer and wind visual layer and lets you pass
`kp`, `ki`, `kd`, optional `height`, `wind_magnitude_n`, 3D
`wind_direction=(dx, dy, dz)`, optional route following (`follow_route=True`),
wind visibility, plots, and timing controls for repeatable flight tests.
"""

from typing import Dict, Iterable, List, Optional, Sequence, Tuple, Union
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from IPython.display import HTML

from params import QuadParams
from controller import ControllerGains, PIDGains, default_gains
from simulator import SimConfig, run_stabilization_sim
from droneVisual import create_drone_layer, resolve_valid_height
from wind import WindModel, create_wind_layer
from guidance import PathFollowerConfig, load_default_route
from plots import plot_flight, compute_metrics, print_metrics

GainInput = Union[PIDGains, Tuple[float, float, float], None]
DEFAULT_EMBED_LIMIT_MB = 100.0
DEFAULT_MAX_FRAMES = 180


def _build_gains(
    kp: Optional[float] = None,
    ki: Optional[float] = None,
    kd: Optional[float] = None,
    roll_gains: GainInput = None,
    pitch_gains: GainInput = None,
    yaw_gains: GainInput = None,
    altitude_gains: GainInput = None,
) -> ControllerGains:
    """Build a `ControllerGains` object from scalar PID values or per-axis specs."""
    base = default_gains()

    def to_pid(spec: GainInput, fallback: PIDGains) -> PIDGains:
        if spec is None:
            return fallback
        if isinstance(spec, PIDGains):
            return spec
        return PIDGains(kp=float(spec[0]), ki=float(spec[1]), kd=float(spec[2]))

    alt = to_pid(altitude_gains, base.altitude)
    rl = to_pid(roll_gains, base.roll)
    pt = to_pid(pitch_gains, base.pitch)
    yw = to_pid(yaw_gains, base.yaw)

    if kp is not None or ki is not None or kd is not None:
        new_kp = rl.kp if kp is None else float(kp)
        new_ki = rl.ki if ki is None else float(ki)
        new_kd = rl.kd if kd is None else float(kd)
        if roll_gains is None:
            rl = PIDGains(kp=new_kp, ki=new_ki, kd=new_kd)
        if pitch_gains is None:
            pt = PIDGains(kp=new_kp, ki=new_ki, kd=new_kd)

    return ControllerGains(altitude=alt, roll=rl, pitch=pt, yaw=yw)


def _compute_indices(total_samples: int, stride: int, max_frames: int) -> List[int]:
    """Compute sampled frame indices while capping total frames to keep animations smooth."""
    step = max(1, int(stride))
    indices = list(range(0, total_samples, step))
    if max_frames > 0 and len(indices) > max_frames:
        extra_step = (len(indices) + max_frames - 1) // max_frames
        indices = indices[::extra_step]
    return indices if indices else [0]


def print_rotor_table(
    logs: Dict[str, List],
    sample_times: Iterable[float] = (1.0, 2.5, 3.5, 5.0, 8.0),
) -> None:
    """Print a compact per-rotor speed (`w1..w4`) and ESC PWM (`pwm1..pwm4`) summary."""
    t_list = logs.get("t", [])
    if not t_list:
        print("No log samples available.")
        return

    header = (
        f"{'t(s)':>5} | {'z(m)':>5} | {'roll':>6} | {'pitch':>6} | "
        f"{'w1':>6} {'w2':>6} {'w3':>6} {'w4':>6} | {'pwm1..4 (us)'}"
    )
    print(header)
    print("-" * len(header))

    for target_t in sample_times:
        idx = min(range(len(t_list)), key=lambda k: abs(t_list[k] - target_t))
        ws = [logs[f"w{m}"][idx] for m in range(1, 5)]
        pwms = [int(round(logs[f"pwm{m}"][idx])) for m in range(1, 5)]
        print(
            f"{t_list[idx]:5.2f} | "
            f"{logs['z'][idx]:5.2f} | "
            f"{logs['roll_deg'][idx]:6.1f} | "
            f"{logs['pitch_deg'][idx]:6.1f} | "
            f"{ws[0]:6.1f} {ws[1]:6.1f} {ws[2]:6.1f} {ws[3]:6.1f} | "
            f"{pwms}"
        )


def render(
    p: QuadParams,
    height: Optional[float] = None,
    wind_magnitude_n: float = 0.0,
    wind_direction: Tuple[float, float, float] = (1.0, 0.0, 0.0),
    wind_start_time: float = 2.0,
    wind_duration: float = 1.5,
    wind_lever_arm_m: float = 0.08,
    show_wind: bool = True,
    follow_route: bool = False,
    route_path: Optional[str] = None,
    route_max_distance_m: Optional[float] = None,
    waypoints_xy: Optional[Sequence[Tuple[float, float]]] = None,
    path_cfg: Optional[PathFollowerConfig] = None,
    route_label: str = "Muri Okunola -> Civic Towers",
    top_down: Optional[bool] = None,
    kp: Optional[float] = None,
    ki: Optional[float] = None,
    kd: Optional[float] = None,
    roll_gains: GainInput = None,
    pitch_gains: GainInput = None,
    yaw_gains: GainInput = None,
    altitude_gains: GainInput = None,
    liftoff_time: float = 0.8,
    duration: float = 6.0,
    dt: float = 0.01,
    stride: int = 6,
    max_frames: int = DEFAULT_MAX_FRAMES,
    interval_ms: int = 40,
    embed_limit_mb: float = DEFAULT_EMBED_LIMIT_MB,
    return_logs: bool = False,
    animate: bool = True,
    plot: bool = False,
):
    """
    Run a flight test and optionally plot metrics and/or render the 3D animation.
    Set `follow_route=True` to automatically load `output/route.geojson` or `output/rute.csv`.
    """
    target_h = resolve_valid_height(height, p)
    gains = _build_gains(
        kp=kp,
        ki=ki,
        kd=kd,
        roll_gains=roll_gains,
        pitch_gains=pitch_gains,
        yaw_gains=yaw_gains,
        altitude_gains=altitude_gains,
    )

    wind = WindModel(
        magnitude_n=float(wind_magnitude_n),
        direction=wind_direction,
        start_time=float(wind_start_time),
        end_time=float(wind_start_time) + float(wind_duration),
        lever_arm_m=float(wind_lever_arm_m),
    )

    resolved_waypoints: Optional[Sequence[Tuple[float, float]]] = waypoints_xy
    if resolved_waypoints is None and (follow_route or route_path is not None):
        loaded = load_default_route(route_path=route_path, max_distance_m=route_max_distance_m)
        if not loaded:
            raise FileNotFoundError(
                "Could not find route file in `output/route.geojson` or `output/rute.csv`."
            )
        resolved_waypoints = loaded

    cfg = SimConfig(
        dt=dt,
        duration=duration,
        liftoff_time=liftoff_time,
        target_z_hover=target_h,
    )
    logs = run_stabilization_sim(
        p=p,
        gains=gains,
        cfg=cfg,
        wind=wind,
        waypoints_xy=resolved_waypoints,
        path_cfg=path_cfg,
        route_label=route_label,
    )

    if plot:
        plot_flight(logs, p, wind, title=f"Flight test, target {target_h} m")
        print_metrics(compute_metrics(logs, p, wind))

    if not animate:
        return logs if return_logs else None

    use_top_down = bool(resolved_waypoints) if top_down is None else bool(top_down)

    indices = _compute_indices(len(logs["t"]), stride=stride, max_frames=max_frames)
    fig, ax, update_drone = create_drone_layer(
        p=p,
        logs=logs,
        indices=indices,
        z_max_hint=target_h + 0.5,
        waypoints_xy=resolved_waypoints,
        top_down=use_top_down,
    )

    wind_artists = []
    update_wind = None
    if show_wind:
        update_wind, wind_artists = create_wind_layer(ax=ax, wind=wind, anchor_z=target_h)

    def merged_step(frame_idx: int):
        log_idx = indices[frame_idx]
        t_now = logs["t"][log_idx]
        if update_wind is not None:
            wind_note = update_wind(t_now)
        else:
            wind_note = f"Wind {wind.magnitude_n:.2f}N" if wind.is_active(t_now) else "No Wind"
        drone_artists = update_drone(frame_idx, log_idx, status_note=wind_note)
        return drone_artists + wind_artists

    if float(plt.rcParams.get("animation.embed_limit", 20.0)) < float(embed_limit_mb):
        plt.rcParams["animation.embed_limit"] = float(embed_limit_mb)

    anim = FuncAnimation(
        fig,
        merged_step,
        frames=len(indices),
        interval=interval_ms,
        blit=False,
    )
    plt.close(fig)
    html_player = HTML(anim.to_jshtml())

    if return_logs:
        return html_player, logs
    return html_player