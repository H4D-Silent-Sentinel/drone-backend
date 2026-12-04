"""Getting around known buildings when the target is out of sight.

Line of sight and routing use the same building boxes as the virtual walls
(SafetyLimits.obstacles: (x0, y0, x1, y1, height) meters east/north of an origin).
When a cue is behind buildings, the pursuer follows the shortest street route at its
current height instead of the straight line, which would run it into (or along) walls.
"""

from __future__ import annotations

import heapq
import math


def line_blocked(p, q, boxes) -> bool:
    """Whether the straight line p -> q (e, n, up) passes through a box (slab test)."""
    for x0, y0, x1, y1, h in boxes:
        t0, t1 = 0.0, 1.0
        for lo, hi, a, d in ((x0, x1, p[0], q[0] - p[0]), (y0, y1, p[1], q[1] - p[1]), (0.0, h, p[2], q[2] - p[2])):
            if abs(d) < 1e-9:
                if a < lo or a > hi:
                    break
                continue
            ta, tb = (lo - a) / d, (hi - a) / d
            if ta > tb:
                ta, tb = tb, ta
            t0, t1 = max(t0, ta), min(t1, tb)
            if t0 > t1:
                break
        else:
            return True
    return False


class Router:
    """A* over a grid of the area around the boxes, at a given flight height."""

    def __init__(self, boxes, cell_m: float = 5.0, margin_m: float = 4.0, pad_m: float = 150.0):
        self.boxes, self.cell, self.margin = list(boxes), cell_m, margin_m
        xs = [b[0] for b in self.boxes] + [b[2] for b in self.boxes]
        ys = [b[1] for b in self.boxes] + [b[3] for b in self.boxes]
        self.x0, self.y0 = min(xs) - pad_m, min(ys) - pad_m
        self.nx = int((max(xs) + pad_m - self.x0) / cell_m) + 1
        self.ny = int((max(ys) + pad_m - self.y0) / cell_m) + 1
        self._cache: dict[int, set] = {}

    def _blocked_cells(self, alt: float) -> set:
        key = int(alt // 5)
        if key not in self._cache:
            cells = set()
            for x0, y0, x1, y1, h in self.boxes:
                if alt > h + self.margin:
                    continue
                for i in range(int((x0 - self.margin - self.x0) / self.cell), int((x1 + self.margin - self.x0) / self.cell) + 1):
                    for j in range(int((y0 - self.margin - self.y0) / self.cell), int((y1 + self.margin - self.y0) / self.cell) + 1):
                        cells.add((i, j))
            self._cache[key] = cells
        return self._cache[key]

    def _cell(self, e: float, n: float):
        return (min(self.nx - 1, max(0, int((e - self.x0) / self.cell))),
                min(self.ny - 1, max(0, int((n - self.y0) / self.cell))))

    def _center(self, c):
        return self.x0 + (c[0] + 0.5) * self.cell, self.y0 + (c[1] + 0.5) * self.cell

    def path(self, start, goal, alt: float, max_nodes: int = 20000):
        """Waypoints (e, n) from start to goal avoiding buildings at height `alt`, or None."""
        blocked = self._blocked_cells(alt)
        s, g = self._cell(*start), self._cell(*goal)
        if g in blocked:  # the goal sits over a building at this height: aim for the nearest free cell
            free = [(abs(i - g[0]) + abs(j - g[1]), (i, j)) for i in range(g[0] - 6, g[0] + 7)
                    for j in range(g[1] - 6, g[1] + 7) if (i, j) not in blocked]
            if not free:
                return None
            g = min(free)[1]
        steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        openq = [(0.0, 0.0, s)]
        came, cost = {s: None}, {s: 0.0}
        n = 0
        while openq and n < max_nodes:
            _, c, cur = heapq.heappop(openq)
            n += 1
            if cur == g:
                out = []
                while cur is not None:
                    out.append(self._center(cur))
                    cur = came[cur]
                return out[::-1]
            for di, dj, w in steps:
                nxt = (cur[0] + di, cur[1] + dj)
                if not (0 <= nxt[0] < self.nx and 0 <= nxt[1] < self.ny) or nxt in blocked:
                    continue
                if di and dj and ((cur[0] + di, cur[1]) in blocked or (cur[0], cur[1] + dj) in blocked):
                    continue  # no cutting corners
                nc = c + w
                if nc < cost.get(nxt, 1e18):
                    cost[nxt], came[nxt] = nc, cur
                    heapq.heappush(openq, (nc + math.dist(nxt, g), nc, nxt))
        return None

    def steer(self, start, goal, alt: float, lookahead_m: float = 15.0):
        """(point to head for, path length) along the route, or None if there is no route."""
        pts = self.path(start, goal, alt)
        if not pts:
            return None
        length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        aim = pts[-1]
        for p in pts[1:]:
            if math.dist(start, p) >= lookahead_m and not line_blocked((*start, alt), (*p, alt), self.boxes):
                aim = p
            elif line_blocked((*start, alt), (*p, alt), self.boxes):
                break
        return aim, length
