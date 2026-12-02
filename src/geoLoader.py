"""
Step 1: load a GeoJSON file and split it into start, goal and obstacle polygons.

GeoJSON stores every coordinate as [longitude, latitude]  (x first, y second).
That is the opposite of how people usually say "lat, lon", so we keep
everything in (lon, lat) order throughout this project.
"""
import json
from dataclasses import dataclass
from pathlib import Path


@dataclass
class MapFeatures:
    start: tuple        # (lon, lat)
    goal: tuple         # (lon, lat)
    obstacles: list     # one entry per polygon: a list of rings.
                        # ring 0 = outer boundary, any other ring = a hole.
                        # each ring = list of (lon, lat) tuples


START_NAMES = {"start", "origin", "from", "a"}
GOAL_NAMES = {"end", "goal", "destination", "to", "b"}


def _feature_name(feature):
    """Read a label from the feature's properties (geojson.io lets you add them)."""
    props = feature.get("properties") or {}
    for key in ("name", "title", "label", "Name", "Title"):
        if props.get(key):
            return str(props[key]).strip().lower()
    return ""


def _rings(polygon_coords):
    """GeoJSON polygon -> list of rings of (lon, lat). Drops any altitude value."""
    return [[(pt[0], pt[1]) for pt in ring] for ring in polygon_coords]


def load_geojson(path):
    path = Path(path)
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)

    if data.get("type") == "FeatureCollection":
        features = data["features"]
    elif data.get("type") == "Feature":
        features = [data]
    else:
        raise ValueError(f"{path.name}: expected a FeatureCollection, got {data.get('type')!r}")

    points = []        # (name, (lon, lat))
    obstacles = []
    ignored = 0

    for feat in features:
        geom = feat.get("geometry") or {}
        gtype, coords = geom.get("type"), geom.get("coordinates")

        if gtype == "Point":
            points.append((_feature_name(feat), (coords[0], coords[1])))
        elif gtype == "Polygon":
            obstacles.append(_rings(coords))
        elif gtype == "MultiPolygon":
            for poly in coords:
                obstacles.append(_rings(poly))
        else:
            ignored += 1       # LineStrings etc. (your hand-drawn blue line)

    start = next((p for n, p in points if n in START_NAMES), None)
    goal = next((p for n, p in points if n in GOAL_NAMES), None)

    if start is None or goal is None:
        if len(points) < 2:
            raise ValueError("Need two Point features in the GeoJSON: a start and an end.")
        start, goal = points[0][1], points[1][1]
        print("WARNING: no Points named 'start'/'end', so I used the first Point as the "
              "start and the second as the goal. Add a 'name' property in geojson.io to be sure.")

    print(f"Loaded {path.name}: start={start}, goal={goal}, "
          f"{len(obstacles)} obstacle polygon(s), {ignored} other shape(s) ignored")
    return MapFeatures(start=start, goal=goal, obstacles=obstacles)