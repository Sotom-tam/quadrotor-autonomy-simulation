"""
Step 4: A* search on the boolean grid.

Score for every candidate cell:   f = g + h
  g = exact cost from the start to this cell (straight step = 1, diagonal = sqrt(2))
  h = straight-line distance from this cell to the goal (a guess that never overestimates)
"""
import heapq
import math
from dataclasses import dataclass

SQRT2 = math.sqrt(2.0)

# (row change, col change, step cost)
MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
         (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]


@dataclass
class SearchResult:
    path: list          # list of (row, col) from start to goal, or None if no route exists
    cost: float         # path cost in cell-lengths
    expanded: int       # how many cells A* had to examine


def _h(cell, goal):
    return math.hypot(cell[0] - goal[0], cell[1] - goal[1])


def astar(blocked, start, goal):
    rows, cols = blocked.shape
    start, goal = tuple(start), tuple(goal)

    if blocked[start]:
        raise ValueError(f"Start cell {start} is blocked (inside an obstacle or its buffer).")
    if blocked[goal]:
        raise ValueError(f"Goal cell {goal} is blocked (inside an obstacle or its buffer).")

    tie = 0                                        # tie-breaker so the heap never compares cells
    open_heap = [(_h(start, goal), tie, start)]    # candidates, lowest f first
    g = {start: 0.0}
    parent = {}
    closed = set()

    while open_heap:
        _, _, cur = heapq.heappop(open_heap)       # 1. pop the lowest f
        if cur in closed:
            continue                               #    (stale duplicate entry)
        if cur == goal:                            # reached the goal: walk the parents back
            path = [cur]
            while path[-1] != start:
                path.append(parent[path[-1]])
            path.reverse()
            return SearchResult(path, g[cur], len(closed))
        closed.add(cur)

        r, c = cur
        for dr, dc, step in MOVES:                 # 2. look at the 8 neighbours
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols):
                continue                           #    off the map
            if blocked[nr, nc] or (nr, nc) in closed:
                continue                           #    obstacle, or already finished
            if dr != 0 and dc != 0 and (blocked[r + dr, c] or blocked[r, c + dc]):
                continue                           #    no squeezing diagonally between two obstacle cells
            new_g = g[cur] + step                  # 3. cost of reaching it through `cur`
            if new_g < g.get((nr, nc), math.inf):  #    only keep it if it is the best way found so far
                g[(nr, nc)] = new_g
                parent[(nr, nc)] = cur
                tie += 1
                heapq.heappush(open_heap, (new_g + _h((nr, nc), goal), tie, (nr, nc)))

    return SearchResult(None, math.inf, len(closed))   # open list ran dry: no route