"""
plots.py
--------
Static plots + numeric metrics for a flight log produced by run_stabilization_sim().
Metrics map to the hover success targets (altitude overshoot/settling, tilt recovery, motor limits).
"""
from typing import Dict, List, Optional
import numpy as np
import matplotlib.pyplot as plt

from params import QuadParams
from wind import WindModel


def compute_metrics(logs: Dict[str, List], p: QuadParams, wind: Optional[WindModel] = None,
                    band: float = 0.02, level_tol_deg: float = 0.5) -> Dict[str, float]:
    t = np.asarray(logs["t"])
    z = np.asarray(logs["z"])
    tz = np.asarray(logs["target_z"])
    roll = np.asarray(logs["roll_deg"])
    pitch = np.asarray(logs["pitch_deg"])
    w = np.array([logs["w1"], logs["w2"], logs["w3"], logs["w4"]])

    m: Dict[str, float] = {}
    flying = tz > 0.0
    if flying.any():
        target = float(tz[flying][-1])
        t0 = float(t[flying][0])
        m["target_z_m"] = target
        m["altitude_overshoot_pct"] = max(0.0, (z.max() - target) / target * 100.0)
        outside = np.where(np.abs(z - target) > band * target)[0]
        if len(outside) == 0:
            m["settling_time_s"] = 0.0
        elif outside[-1] >= len(t) - 1:
            m["settling_time_s"] = float("nan")   # never settled inside the run
        else:
            m["settling_time_s"] = float(t[outside[-1] + 1] - t0)

    if wind is not None and wind.magnitude_n > 0.0:
        win = (t >= wind.start_time) & (t <= wind.end_time + 2.0)
        tilt = np.maximum(np.abs(roll), np.abs(pitch))
        m["peak_tilt_in_wind_deg"] = float(tilt[win].max()) if win.any() else 0.0
        after = np.where((t > wind.end_time) & (tilt > level_tol_deg))[0]
        if len(after) == 0:
            m["tilt_recovery_s"] = 0.0
        elif after[-1] >= len(t) - 1:
            m["tilt_recovery_s"] = float("nan")
        else:
            m["tilt_recovery_s"] = float(t[after[-1] + 1] - wind.end_time)

    m["peak_tilt_overall_deg"] = float(np.maximum(np.abs(roll), np.abs(pitch)).max())
    at_limit = ((w >= p.omega_max - 1e-6) | (w <= p.omega_min + 1e-6)).any(axis=0) & flying
    m["motor_limit_steps"] = int(at_limit.sum())
    return m


def print_metrics(metrics: Dict[str, float]) -> None:
    labels = {
        "target_z_m": ("Target altitude", "m"),
        "altitude_overshoot_pct": ("Altitude overshoot", "%  (goal < 5)"),
        "settling_time_s": ("Altitude settling time (2%)", "s  (goal < 3)"),
        "peak_tilt_in_wind_deg": ("Peak tilt during/after gust", "deg"),
        "tilt_recovery_s": ("Tilt recovery after gust ends", "s  (goal ~1)"),
        "peak_tilt_overall_deg": ("Peak tilt overall", "deg"),
        "motor_limit_steps": ("Time steps with a motor at its limit", "steps  (goal 0)"),
    }
    print("Flight metrics")
    print("-" * 52)
    for k, (name, unit) in labels.items():
        if k in metrics:
            v = metrics[k]
            val = "never settled" if (isinstance(v, float) and np.isnan(v)) else (f"{v:.2f}" if isinstance(v, float) else str(v))
            print(f"{name:<36} {val:>8} {unit}")


def plot_flight(logs: Dict[str, List], p: QuadParams, wind: Optional[WindModel] = None,
                title: str = "Flight test", show: bool = True):
    t = np.asarray(logs["t"])
    fig, axes = plt.subplots(4, 1, figsize=(9, 10), sharex=True)

    def shade_wind(ax):
        if wind is not None and wind.magnitude_n > 0.0:
            ax.axvspan(wind.start_time, wind.end_time, color="#3a86ff", alpha=0.15,
                       label=f"wind {wind.magnitude_n:.2f} N")

    # 1. altitude
    ax = axes[0]
    ax.plot(t, logs["z"], label="altitude z")
    ax.plot(t, logs["target_z"], "--", color="gray", label="target")
    flying = np.asarray(logs["target_z"]) > 0
    if flying.any():
        tgt = float(np.asarray(logs["target_z"])[flying][-1])
        ax.axhspan(tgt * 0.98, tgt * 1.02, color="green", alpha=0.12, label="±2% band")
    shade_wind(ax)
    ax.set_ylabel("Altitude (m)"); ax.legend(loc="lower right", fontsize=8); ax.grid(alpha=0.3)

    # 2. attitude
    ax = axes[1]
    ax.plot(t, logs["roll_deg"], label="roll")
    ax.plot(t, logs["pitch_deg"], label="pitch")
    ax.axhline(0, color="gray", lw=0.8)
    ax.axhline(p.max_safe_tilt_deg, color="red", ls=":", lw=1, label="safe tilt limit")
    ax.axhline(-p.max_safe_tilt_deg, color="red", ls=":", lw=1)
    shade_wind(ax)
    ax.set_ylabel("Tilt (deg)"); ax.legend(loc="upper right", fontsize=8); ax.grid(alpha=0.3)

    # 3. rotor speeds
    ax = axes[2]
    for k in ("w1", "w2", "w3", "w4"):
        ax.plot(t, logs[k], label=k, lw=1.2)
    ax.axhline(p.omega_max, color="red", ls=":", lw=1, label="max speed")
    ax.axhline(p.omega_min, color="orange", ls=":", lw=1, label="idle speed")
    shade_wind(ax)
    ax.set_ylabel("Rotor speed (rad/s)"); ax.legend(loc="upper right", fontsize=8, ncol=3); ax.grid(alpha=0.3)

    # 4. total thrust
    ax = axes[3]
    ax.plot(t, logs["thrust"], label="total thrust")
    ax.axhline(p.T_hover, color="gray", ls="--", label="hover thrust (m·g)")
    ax.axhline(p.T_total_max, color="red", ls=":", label="max thrust")
    shade_wind(ax)
    ax.set_ylabel("Thrust (N)"); ax.set_xlabel("Time (s)")
    ax.legend(loc="upper right", fontsize=8); ax.grid(alpha=0.3)

    fig.suptitle(title)
    fig.tight_layout()
    if show:
        plt.show()
    return fig