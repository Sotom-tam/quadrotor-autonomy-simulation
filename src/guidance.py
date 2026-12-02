"""
guidance.py
-----------
Outer position & waypoint-following loop for 6-DOF path tracking.
Converts (x, y) waypoint errors into desired roll and pitch tilt angles
while enforcing a steady cruise speed and printing a mission summary.
"""

from dataclasses import dataclass
import math
from typing import List, Sequence, Tuple
from params import QuadParams
import csv
import json


import os
from typing import Optional


from pathlib import Path
from typing import Optional


def load_default_route(
    route_path: Optional[str] = None,
    max_distance_m: Optional[float] = None,
) -> List[Tuple[float, float]]:
    """
    Load route waypoints as local (x_m, y_m) from `route_path` if given,
    otherwise check `<project_root>/output/` (sibling of `src/`) for
    `route.geojson` or `rute.csv`.
    """
    project_root = Path(__file__).resolve().parent.parent
    output_dir = project_root / "output"

    candidates: List[Path] = []
    if route_path:
        p_in = Path(route_path)
        candidates.append(p_in if p_in.is_absolute() else project_root / p_in)
    else:
        candidates.extend([
            output_dir / "route.geojson",
            output_dir / "rute.csv",
            Path.cwd() / "output" / "route.geojson",
            Path.cwd() / "output" / "rute.csv",
        ])
        if output_dir.is_dir():
            candidates.extend(sorted(output_dir.glob("*.geojson")))
            candidates.extend(sorted(output_dir.glob("*.csv")))

    for candidate in candidates:
        if candidate.is_file():
            suffix = candidate.suffix.lower()
            if suffix == ".csv":
                return load_waypoints_from_csv(str(candidate), max_distance_m=max_distance_m)
            if suffix in (".geojson", ".json"):
                pts = load_waypoints_from_geojson(str(candidate))
                if max_distance_m is not None and len(pts) >= 2:
                    trimmed: List[Tuple[float, float]] = [pts[0]]
                    acc = 0.0
                    for i in range(1, len(pts)):
                        acc += math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
                        trimmed.append(pts[i])
                        if acc >= max_distance_m:
                            break
                    return trimmed
                return pts

    return []

def coords_lonlat_to_local_xy(coords: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
    """Convert [(lon, lat), ...] in degrees to local [(x_m, y_m), ...] starting at (0, 0)."""
    if not coords:
        return []
    lon0, lat0 = coords[0]
    m_per_deg_lat = 111320.0
    m_per_deg_lon = 111320.0 * math.cos(math.radians(lat0))
    return [
        ((lon - lon0) * m_per_deg_lon, (lat - lat0) * m_per_deg_lat)
        for lon, lat in coords
    ]


def load_waypoints_from_csv(csv_path: str, max_distance_m: float = None) -> List[Tuple[float, float]]:
    """Load (x_m, y_m) from your route CSV, optionally slicing up to `max_distance_m` (e.g. 1100.0)."""
    coords: List[Tuple[float, float]] = []
    with open(csv_path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            dist = float(row["distance_m"])
            coords.append((float(row["lon"]), float(row["lat"])))
            if max_distance_m is not None and dist >= max_distance_m:
                break
    return coords_lonlat_to_local_xy(coords)


def load_waypoints_from_geojson(geojson_path: str) -> List[Tuple[float, float]]:
    """Load LineString (x_m, y_m) waypoints from your A* route GeoJSON."""
    with open(geojson_path, encoding="utf-8") as f:
        data = json.load(f)
    line_coords = data["features"][0]["geometry"]["coordinates"]
    return coords_lonlat_to_local_xy([(pt[0], pt[1]) for pt in line_coords])

@dataclass
class PathFollowerConfig:
    cruise_speed_mps: float = 6.0      # Steady target speed along the route (m/s)
    max_tilt_deg: float = 20.0         # Safety clamp on commanded roll & pitch (deg)
    waypoint_radius_m: float = 5.0     # Distance threshold to advance to next waypoint
    kp_pos: float = 1.2                # Position error -> desired velocity gain (1/s)
    kp_vel: float = 2.2                # Velocity error -> desired accel gain (1/s)
    kd_vel: float = 0.25               # Damping on velocity error


def route_distance_meters(waypoints_xy: Sequence[Tuple[float, float]]) -> float:
    """Total Euclidean distance (m) along a sequence of (x, y) waypoints in meters."""
    if len(waypoints_xy) < 2:
        return 0.0
    total = 0.0
    for i in range(len(waypoints_xy) - 1):
        dx = waypoints_xy[i + 1][0] - waypoints_xy[i][0]
        dy = waypoints_xy[i + 1][1] - waypoints_xy[i][1]
        total += math.hypot(dx, dy)
    return total


def print_mission_brief(
    waypoints_xy: Sequence[Tuple[float, float]],
    cruise_speed_mps: float,
    label: str = "Muri Okunola -> Civic Towers",
) -> Tuple[float, float]:
    """
    Print speed, total distance, and estimated flight time in minutes at start.
    Returns `(distance_m, eta_minutes)`.
    """
    dist_m = route_distance_meters(waypoints_xy)
    speed = max(0.1, float(cruise_speed_mps))
    eta_seconds = dist_m / speed
    eta_minutes = eta_seconds / 60.0

    print(f"=== Route Brief: {label} ===")
    print(f"  Steady Speed : {speed:.2f} m/s ({speed * 3.6:.1f} km/h)")
    print(f"  Distance     : {dist_m:.1f} m ({dist_m / 1000.0:.2f} km)")
    print(f"  Est. Time    : {eta_minutes:.2f} min ({eta_seconds:.1f} s)")
    print("=" * 36)
    return dist_m, eta_minutes


def select_waypoint(
    x: float,
    y: float,
    waypoints_xy: Sequence[Tuple[float, float]],
    wp_index: int,
    radius_m: float,
) -> Tuple[Tuple[float, float], int]:
    """Return `(target_x, target_y)` and updated `wp_index`."""
    if not waypoints_xy:
        return (x, y), 0

    idx = min(wp_index, len(waypoints_xy) - 1)
    tx, ty = waypoints_xy[idx]

    # Advance if within capture radius and not yet at the final waypoint
    while idx < len(waypoints_xy) - 1 and math.hypot(tx - x, ty - y) <= radius_m:
        idx += 1
        tx, ty = waypoints_xy[idx]

    return (tx, ty), idx


def compute_desired_tilt(
    x: float,
    y: float,
    vx: float,
    vy: float,
    yaw_rad: float,
    target_x: float,
    target_y: float,
    p: QuadParams,
    cfg: PathFollowerConfig,
    prev_vx_err: float = 0.0,
    dt: float = 0.01,
) -> Tuple[float, float, float]:
    """
    Outer loop:
      1. Compute world-frame position error toward `(target_x, target_y)`.
      2. Cap desired velocity to `cfg.cruise_speed_mps` for steady movement.
      3. Compute desired horizontal acceleration and convert to `(target_roll_rad, target_pitch_rad)`.
    Returns `(target_roll_rad, target_pitch_rad, vx_err)`.
    """
    err_x = target_x - x
    err_y = target_y - y
    dist = math.hypot(err_x, err_y)

    # Desired velocity pointing toward waypoint, capped at steady cruise speed
    if dist > 1e-6:
        dir_x = err_x / dist
        dir_y = err_y / dist
        desired_speed = min(cfg.cruise_speed_mps, cfg.kp_pos * dist)
        vx_des = dir_x * desired_speed
        vy_des = dir_y * desired_speed
    else:
        vx_des = 0.0
        vy_des = 0.0

    vx_err = vx_des - vx
    vy_err = vy_des - vy
    vx_err_deriv = (vx_err - prev_vx_err) / max(dt, 1e-6)

    # World-frame desired acceleration
    ax_world = cfg.kp_vel * vx_err + cfg.kd_vel * vx_err_deriv
    ay_world = cfg.kp_vel * vy_err

    # Rotate world horizontal acceleration into body frame using yaw
    cos_y = math.cos(yaw_rad)
    sin_y = math.sin(yaw_rad)
    ax_body = cos_y * ax_world + sin_y * ay_world
    ay_body = -sin_y * ax_world + cos_y * ay_world

    # Small-angle horizontal acceleration -> pitch & roll
    # Pitch forward (+X body) ~ ax_body / g; Roll right/left (+Y body) ~ ay_body / g
    max_tilt_rad = math.radians(cfg.max_tilt_deg)
    target_pitch_rad = max(-max_tilt_rad, min(max_tilt_rad, ax_body / p.g))
    target_roll_rad = max(-max_tilt_rad, min(max_tilt_rad, -ay_body / p.g))

    return target_roll_rad, target_pitch_rad, vx_err