#!/usr/bin/env python3
"""Grid occupancy + A* untuk jalur menuju mulut gerbang. Obstacle hanya dari kamera, bukan dari config."""
import heapq
import math

import numpy as np

import config as C


class Grid:
    def __init__(self):
        self.xmin, self.ymin = -C.FIELD_W / 2.0, -C.FIELD_H / 2.0
        self.nx = int(round(C.FIELD_W / C.RES))
        self.ny = int(round(C.FIELD_H / C.RES))
        self.xs = self.xmin + (np.arange(self.nx) + 0.5) * C.RES
        self.ys = self.ymin + (np.arange(self.ny) + 0.5) * C.RES
        self.occ = np.zeros((self.ny, self.nx), dtype=bool)
        self._wall_margin()

    def _wall_margin(self):
        lim = C.WALL_INNER - (C.ROBOT_SAFE_R + 0.05)
        self.occ[:, (self.xs < -lim) | (self.xs > lim)] = True
        self.occ[(self.ys < -lim) | (self.ys > lim), :] = True

    def reset(self):
        """Hapus obstacle dinamis; hanya dinding yang tetap."""
        self.occ[:] = False
        self._wall_margin()

    def to_cell(self, x, y):
        return (int(math.floor((y - self.ymin) / C.RES)),
                int(math.floor((x - self.xmin) / C.RES)))

    def to_xy(self, iy, ix):
        return (self.xmin + (ix + 0.5) * C.RES,
                self.ymin + (iy + 0.5) * C.RES)

    def in_bounds(self, iy, ix):
        return 0 <= iy < self.ny and 0 <= ix < self.nx

    def add_disk(self, x, y, r):
        xx, yy = np.meshgrid(self.xs, self.ys)
        self.occ |= (xx - x) ** 2 + (yy - y) ** 2 <= r ** 2

    def free(self, x, y):
        iy, ix = self.to_cell(x, y)
        return self.in_bounds(iy, ix) and not self.occ[iy, ix]

    def line_free(self, a, b):
        n = max(2, int(math.ceil(math.dist(a, b) / (C.RES * 0.4))))
        for i in range(n + 1):
            t = i / n
            if not self.free(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t):
                return False
        return True


_MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
          (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
          (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]


def _nearest_free_cell(grid, cell, radius=4):
    """Sel bebas terdekat dari cell (goal sering tepat di dekat obstacle); None bila tidak ada."""
    best, best_d = None, float('inf')
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            n = (cell[0] + dy, cell[1] + dx)
            if not grid.in_bounds(*n) or grid.occ[n]:
                continue
            d = dy * dy + dx * dx
            if d < best_d:
                best, best_d = n, d
    return best


def astar(grid, start, goal):
    s, g = grid.to_cell(*start), grid.to_cell(*goal)
    if not grid.in_bounds(*s) or not grid.in_bounds(*g):
        raise ValueError(f"start/goal di luar field: {start} -> {goal}")
    if grid.occ[s]:
        raise ValueError(f"start di rintangan: {start}")
    if grid.occ[g]:
        g = _nearest_free_cell(grid, g)
        if g is None:
            raise ValueError(f"goal di rintangan, tidak ada free cell dekat: {goal}")

    def h(c):
        return math.hypot(c[0] - g[0], c[1] - g[1])

    openq = [(h(s), 0.0, s)]
    came = {s: None}
    cost = {s: 0.0}
    while openq:
        _, c0, cur = heapq.heappop(openq)
        if cur == g:
            break
        if c0 > cost.get(cur, math.inf):
            continue
        for dy, dx, w in _MOVES:
            nxt = (cur[0] + dy, cur[1] + dx)
            if not grid.in_bounds(*nxt) or grid.occ[nxt]:
                continue
            if dy and dx and (grid.occ[cur[0] + dy, cur[1]] or grid.occ[cur[0], cur[1] + dx]):
                continue                      # jangan memotong sudut obstacle
            nc = c0 + w
            if nc < cost.get(nxt, math.inf):
                cost[nxt] = nc
                came[nxt] = cur
                heapq.heappush(openq, (nc + h(nxt), nc, nxt))

    if g not in came:
        raise RuntimeError(f"A* gagal: {start} -> {goal}")

    cells, cur = [], g
    while cur is not None:
        cells.append(cur)
        cur = came[cur]
    pts = [grid.to_xy(*c) for c in reversed(cells)]
    pts[0], pts[-1] = start, goal
    return pts


def shortcut(grid, pts):
    """Buang titik antara selama garis lurus antar titik masih bebas."""
    if len(pts) <= 2:
        return list(pts)
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not grid.line_free(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def resample(pts, step=0.10):
    """Rapatkan jalur jadi titik berjarak <= step."""
    if not pts:
        return np.empty((0, 2))
    out = [tuple(pts[0])]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(math.ceil(math.dist(a, b) / step)))
        for k in range(1, n + 1):
            t = k / n
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return np.asarray(out, dtype=float)