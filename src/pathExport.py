"""
Step 5: turn the winning path into waypoints and save them (GeoJSON, CSV, PNG plot).
"""
import csv
import json
import math
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap


def haversine_m(lon1, lat1, lon2, lat2):
    """Great-circle distance in metres between two (lon, lat) points."""
    R = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dphi = p2 - p1
    dlmb = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dlmb / 2) ** 2
    return 2 * R * math.asin(math.sqrt(a))


def cumulative_distance_m(waypoints):
    dist = [0.0]
    for (lon0, lat0), (lon1, lat1) in zip(waypoints[:-1], waypoints[1:]):
        dist.append(dist[-1] + haversine_m(lon0, lat0, lon1, lat1))
    return dist


def save_geojson(waypoints, path):
    """A LineString you can paste straight into geojson.io."""
    length = cumulative_distance_m(waypoints)[-1]
    fc = {
        "type": "FeatureCollection",
        "features": [{
            "type": "Feature",
            "properties": {"name": "A* route", "length_m": round(length, 1),
                           "stroke": "#1f77b4", "stroke-width": 3},
            "geometry": {"type": "LineString", "coordinates": [list(w) for w in waypoints]},
        }],
    }
    Path(path).write_text(json.dumps(fc, indent=2), encoding="utf-8")


def save_csv(waypoints, path):
    dist = cumulative_distance_m(waypoints)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["index", "lon", "lat", "distance_m"])
        for i, ((lon, lat), d) in enumerate(zip(waypoints, dist)):
            w.writerow([i, f"{lon:.6f}", f"{lat:.6f}", f"{d:.1f}"])


def plot_route(grid, waypoints, start, goal, save_to=None, show=True):
    """Map of free space (white), buffer (orange), obstacles (red) and the route."""
    img = np.zeros(grid.blocked.shape, dtype=int)
    img[grid.blocked] = 1            # buffer
    img[grid.raw_blocked] = 2        # obstacle itself
    cmap = ListedColormap(["white", "#ffd9a0", "#d9534f"])
    s = grid.spec

    fig, ax = plt.subplots(figsize=(9, 7))
    ax.imshow(img, origin="lower", cmap=cmap, interpolation="nearest",
              extent=[s.lon_min, s.lon_max, s.lat_min, s.lat_max], vmin=0, vmax=2)
    if waypoints:
        ax.plot([w[0] for w in waypoints], [w[1] for w in waypoints],
                color="#1f77b4", linewidth=2, label="A* route")
    ax.plot(*start, "go", markersize=10, label="start")
    ax.plot(*goal, "b*", markersize=14, label="goal")
    ax.set_xlabel("Longitude")
    ax.set_ylabel("Latitude")
    ax.set_title("Planned route (red = obstacle, orange = safety buffer)")
    ax.legend(loc="lower left")
    fig.tight_layout()
    if save_to:
        fig.savefig(save_to, dpi=150)
    if show:
        plt.show()
    else:
        plt.close(fig)