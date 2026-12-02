"""
Runs the whole path-planning pipeline:
  GeoJSON -> grid -> obstacles -> A* -> waypoints -> files + plot

Run from the repo root:   python src/plan_route.py
"""
from pathlib import Path

from geoLoader import load_geojson
from gridMap import GridSpec, GridMap
from astar import astar
from pathExport import save_geojson, save_csv, plot_route, cumulative_distance_m

# ---- settings you will tweak ---------------------------------------------------------
ROOT = Path(__file__).resolve().parents[1]
GEOJSON_PATH = ROOT / "data" / "muriToTowers.geojson"
OUT_DIR = ROOT / "outputs"

SPEC = GridSpec(lon_min=3.350, lon_max=3.500, lat_min=6.405, lat_max=6.510, cell=0.001)
BUFFER_CELLS = 1        # safety margin around every obstacle, in cells (1 cell is about 110 m)
# ---------------------------------------------------------------------------------------


def plan(geojson_path=GEOJSON_PATH, spec=SPEC, buffer_cells=BUFFER_CELLS, show=True):
    OUT_DIR.mkdir(exist_ok=True)

    # 1. load
    features = load_geojson(geojson_path)

    # 2 + 3. grid and obstacles
    grid = GridMap(spec)
    grid.stamp_obstacles(features.obstacles)
    grid.inflate(buffer_cells)
    grid.summary()

    start_cell = grid.to_cell(*features.start)
    goal_cell = grid.to_cell(*features.goal)
    for name, cell in (("start", start_cell), ("goal", goal_cell)):
        if not grid.in_bounds(*cell):
            raise ValueError(f"The {name} point is outside the grid. Widen the bounds in SPEC.")

    # 4. search
    result = astar(grid.blocked, start_cell, goal_cell)
    if result.path is None:
        print(f"No route found (examined {result.expanded} cells). "
              f"Try a smaller BUFFER_CELLS or check that no wall of obstacles seals the goal off.")
        plot_route(grid, [], features.start, features.goal, OUT_DIR / "route.png", show)
        return None

    # 5. waypoints and export (first and last point are your exact start and goal)
    waypoints = [grid.to_lonlat(r, c) for r, c in result.path]
    waypoints[0], waypoints[-1] = features.start, features.goal
    length_m = cumulative_distance_m(waypoints)[-1]
    print(f"Route found: {len(waypoints)} waypoints, {length_m / 1000:.2f} km, "
          f"{result.expanded} cells examined")

    save_geojson(waypoints, OUT_DIR / "route.geojson")
    save_csv(waypoints, OUT_DIR / "route.csv")
    plot_route(grid, waypoints, features.start, features.goal, OUT_DIR / "route.png", show)
    return waypoints


if __name__ == "__main__":
    plan()