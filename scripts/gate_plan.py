#!/usr/bin/env python3
"""Perencanaan jalur ke gerbang: kurva Hermite, atau A* pada grid berisi balok + dinding."""
import math

import config as C
from utils import wrap
import planner

APPROACH = 0.45
LOOKAHEAD = 0.15
APPROACH_EXTRA = 0.25   # m: mulut gerbang digeser mundur sebanyak ini bila arah robot beda >= 1 rad dari arah gerbang


class GatePlanMixin:
    def _curve(self, pose, mouth, h, gate):
        """Kurva Hermite dari pose robot (arah = yaw) ke mulut gerbang (arah = h): sudah lurus
        dan di tengah saat tiba di mulut. None bila memotong bidang gerbang / menyenggol balok lain."""
        x, y, yaw = pose
        d = math.dist((x, y), mouth)
        if d < 0.05:
            return None
        t0, t1 = (math.cos(yaw) * d, math.sin(yaw) * d), (math.cos(h) * d, math.sin(h) * d)
        cx, cy, c, s = gate[0], gate[1], math.cos(h), math.sin(h)
        gb = self._gate_buoys()
        others = [p for p in self._landmarks() if min(math.dist(p, q) for q in gb) > 0.12]
        pts = []
        for k in range(21):
            u = k / 20.0
            h00, h10, h01, h11 = 2*u**3 - 3*u**2 + 1, u**3 - 2*u**2 + u, -2*u**3 + 3*u**2, u**3 - u**2
            px = h00 * x + h10 * t0[0] + h01 * mouth[0] + h11 * t1[0]
            py = h00 * y + h10 * t0[1] + h01 * mouth[1] + h11 * t1[1]
            if (px - cx) * c + (py - cy) * s > -APPROACH + 0.1:      # jangan melewati bidang gerbang
                return None
            if any(math.dist((px, py), p) < 0.2 for p in others + gb):
                return None
            pts.append((px, py))
        return pts

    def _astar_to(self, pose, mouth, gate):
        """A* + shortcut dari robot ke mulut gerbang; lurus saja bila gagal / berputar terlalu jauh."""
        x, y, _ = pose
        self.grid.reset()
        for p in self._landmarks():
            self.grid.add_disk(*p, min(C.OBSTACLE_R, 0.4 * gate[3]))
        try:
            raw = planner.shortcut(self.grid, planner.astar(self.grid, (x, y), mouth))
            length = sum(math.dist(a, b) for a, b in zip(raw[:-1], raw[1:]))
            if length > 1.4 * math.dist((x, y), mouth) + 0.1:
                raw = [(x, y), mouth]          # jangan memutar jauh dari gerbang
        except (ValueError, RuntimeError):
            raw = [(x, y), mouth]
        return raw

    def _plan(self, pose, gate):
        """Jalur: posisi robot -> mulut gerbang (kurva/A*) -> TENGAH -> keluar."""
        x, y, _ = pose
        cx, cy, h = gate[:3]
        c, s = math.cos(h), math.sin(h)
        along = (x - cx) * c + (y - cy) * s
        lat = -(x - cx) * s + (y - cy) * c
        leave = (cx + 0.15 * c, cy + 0.15 * s)
        app = APPROACH + APPROACH_EXTRA * min(1.0, abs(wrap(h - pose[2])) / 1.0)   # belok tajam: mulut lebih jauh
        beside = along > -app - 0.05 and abs(lat) > gate[3] / 2.0 - 0.03   # di samping balok, bukan di celah
        if along < -app - 0.05 or beside:     # rencanakan sampai mulut gerbang
            mouth = (cx - app * c, cy - app * s)
            curve = self._curve(pose, mouth, h, gate)
            if curve is not None:
                return [tuple(q) for q in planner.resample(curve + [(cx, cy), leave], 0.05)]
            path = [(x, y)] + self._astar_to(pose, mouth, gate)[1:] + [(cx, cy), leave]
        else:                                      # sudah dekat: kejar garis tengah
            t = min(along + LOOKAHEAD, 0.1)
            path = [(x, y), (cx + t * c, cy + t * s), leave]
        return [tuple(q) for q in planner.resample(path, 0.05)]

    def _gate_buoys(self):
        """Dua balok gerbang yang sedang dituju (dunia)."""
        cx, cy, h, gw = self.gate[:4]
        return [(cx - math.sin(h) * gw / 2, cy + math.cos(h) * gw / 2),
                (cx + math.sin(h) * gw / 2, cy - math.cos(h) * gw / 2)]