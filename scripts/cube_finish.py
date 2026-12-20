#!/usr/bin/env python3
"""Perkiraan lokasi finish dan perencanaan parkir di 3 bola biru."""
import math

import config as C


class CubeFinishMixin:
    def _plan_finish(self, pose):
        """Perkirakan lokasi finish dari posisi relatif kedua balok (petunjuk dari config)."""
        b, g = self.cube['blue'], self.cube['green']
        if C.FINISH_HINT_DIST <= 0 or g is None:
            return
        gx, gy = g['p']
        if b is not None:
            base = math.atan2(gy - b['p'][1], gx - b['p'][0]) + math.radians(C.FINISH_HINT_ANGLE)
        else:
            base = pose[2] + math.radians(60)
        self.hint = (gx + C.FINISH_HINT_DIST * math.cos(base), gy + C.FINISH_HINT_DIST * math.sin(base))

        def pt(back, side):
            return (self.hint[0] - back * math.cos(base) - side * math.sin(base),
                    self.hint[1] - back * math.sin(base) + side * math.cos(base))
        self.spots = [pt(0.9, 0.0), pt(1.2, 0.9), pt(1.2, -0.9), pt(2.0, 0.0)]
        self.log.write(f"perkiraan finish={tuple(round(a, 2) for a in self.hint)}\n")

    def _landmark(self):
        """Arah finish yang TERLIHAT sekarang: (sudut dunia, jarak kira-kira) atau None."""
        for m in (self.disc, self.far_ball):
            if m and self.tick - m[1] < 20:
                return m[0], m[2]
        return None

    def _fresh(self):
        return [m for m in self.balls if m['n'] >= 5 and self.tick - m['t'] <= 10]

    def _plan_park(self, pose):
        pts = [m['p'] for m in sorted(self._fresh(), key=lambda m: -m['n'])[:3]]
        gx, gy = sum(p[0] for p in pts) / 3.0, sum(p[1] for p in pts) / 3.0
        pairs = [(0, 1, 2), (0, 2, 1), (1, 2, 0)]
        i, j, k = max(pairs, key=lambda t: math.dist(pts[t[0]], pts[t[1]]))
        a, b, m = pts[i], pts[j], pts[k]
        L = math.dist(a, b)
        nx, ny = -(b[1] - a[1]) / L, (b[0] - a[0]) / L
        off = (m[0] - a[0]) * nx + (m[1] - a[1]) * ny
        if abs(off) < 0.15:
            if (gx - pose[0]) * nx + (gy - pose[1]) * ny < 0:
                nx, ny = -nx, -ny
            mid = sorted(pts, key=lambda p: (p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1]))[1]
            goal = (mid[0] - C.PARK_GAP * nx, mid[1] - C.PARK_GAP * ny)
            pre = (mid[0] - 0.9 * nx, mid[1] - 0.9 * ny)
        else:
            if off > 0:
                nx, ny = -nx, -ny                # (nx, ny) menunjuk ke luar sisi terlebar
            goal = (gx, gy)
            pre = ((a[0] + b[0]) / 2 + 0.4 * nx, (a[1] + b[1]) / 2 + 0.4 * ny)
            nx, ny = -nx, -ny
        self.park = {'pre': pre, 'goal': goal, 'yaw': math.atan2(ny, nx), 'balls': pts}
        self.log.write(f"bola={[(round(p[0], 2), round(p[1], 2)) for p in pts]} parkir={self.park['goal']}\n")