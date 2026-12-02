"""
Steps 2 and 3: build the empty grid, then stamp the obstacles onto it.

Grid conventions (important, so plots do not come out flipped):
  * row 0 is the SOUTH edge, so rows increase going north
  * col 0 is the WEST edge,  so cols increase going east
  * blocked[row, col] is True when that cell cannot be flown through
"""
import math
from dataclasses import dataclass

import numpy as np
from matplotlib.path import Path as MplPath      # reused for point-in-polygon


@dataclass
class GridSpec:
    lon_min: float = 3.350
    lon_max: float = 3.500
    lat_min: float = 6.405
    lat_max: float = 6.510
    cell: float = 0.001          # cell size in degrees (about 110 m near Lagos)


class GridMap:
    def __init__(self, spec: GridSpec):
        self.spec = spec
        self.n_cols = int(math.ceil(round((spec.lon_max - spec.lon_min) / spec.cell, 9)))
        self.n_rows = int(math.ceil(round((spec.lat_max - spec.lat_min) / spec.cell, 9)))
        self.raw_blocked = np.zeros((self.n_rows, self.n_cols), dtype=bool)   # obstacles only
        self.blocked = self.raw_blocked.copy()                                # obstacles + buffer

        # centre of every cell, as an (N, 2) array of [lon, lat], in row-major order
        lons = spec.lon_min + (np.arange(self.n_cols) + 0.5) * spec.cell
        lats = spec.lat_min + (np.arange(self.n_rows) + 0.5) * spec.cell
        lon_grid, lat_grid = np.meshgrid(lons, lats)          # both shaped (n_rows, n_cols)
        self._centres = np.column_stack([lon_grid.ravel(), lat_grid.ravel()])

    # ---- the two helper functions from your plan ---------------------------------
    def to_cell(self, lon, lat):
        """(lon, lat) -> (row, col). The result may be outside the grid: check in_bounds."""
        col = int(math.floor((lon - self.spec.lon_min) / self.spec.cell))
        row = int(math.floor((lat - self.spec.lat_min) / self.spec.cell))
        return row, col

    def to_lonlat(self, row, col):
        """(row, col) -> (lon, lat) of the cell CENTRE."""
        lon = self.spec.lon_min + (col + 0.5) * self.spec.cell
        lat = self.spec.lat_min + (row + 0.5) * self.spec.cell
        return lon, lat

    def in_bounds(self, row, col):
        return 0 <= row < self.n_rows and 0 <= col < self.n_cols

    # ---- step 3: stamp obstacles --------------------------------------------------
    def stamp_obstacles(self, obstacles):
        for rings in obstacles:
            outer, holes = rings[0], rings[1:]

            # (a) interior: every cell whose centre is inside the polygon (and not in a hole)
            inside = MplPath(outer).contains_points(self._centres)
            for hole in holes:
                inside &= ~MplPath(hole).contains_points(self._centres)
            self.raw_blocked |= inside.reshape(self.n_rows, self.n_cols)

            # (b) boundary: every cell the polygon's outline passes through
            for ring in rings:
                self._stamp_outline(ring)

        self.blocked = self.raw_blocked.copy()

    def _stamp_outline(self, ring):
        step = self.spec.cell / 4.0
        for (x0, y0), (x1, y1) in zip(ring[:-1], ring[1:]):
            n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
            for t in np.linspace(0.0, 1.0, n + 1):
                row, col = self.to_cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
                if self.in_bounds(row, col):
                    self.raw_blocked[row, col] = True

    def inflate(self, buffer_cells):
        """Grow every obstacle by `buffer_cells` cells in all directions (square buffer)."""
        n = int(buffer_cells)
        if n <= 0:
            self.blocked = self.raw_blocked.copy()
            return
        padded = np.pad(self.raw_blocked, n, constant_values=False)
        grown = np.zeros_like(self.raw_blocked)
        for dr in range(2 * n + 1):
            for dc in range(2 * n + 1):
                grown |= padded[dr:dr + self.n_rows, dc:dc + self.n_cols]
        self.blocked = grown

    def summary(self):
        total = self.n_rows * self.n_cols
        print(f"Grid {self.n_rows} rows x {self.n_cols} cols = {total} cells | "
              f"obstacle cells: {int(self.raw_blocked.sum())} | "
              f"blocked incl. buffer: {int(self.blocked.sum())}")