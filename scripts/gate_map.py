#!/usr/bin/env python3
"""Peta balok merah/hijau dari kamera + penentuan gerbang (titik tengah merah-hijau)."""
import math

import numpy as np

import config as C
from utils import wrap
from gate_plan import APPROACH
from vision import _camera_to_robot_matrix, pixel_to_world

SKIP_CORRIDOR = 0.35           # m: lebar koridor robot-gerbang untuk deteksi gerbang yang terlompati
PAIR_LO, PAIR_HI = 0.7, 1.4


def _seg_dist(p, a, b):
    """Jarak titik p ke ruas a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


class GateMapMixin:
    def observe(self, blobs, pose):
        self.blobs = blobs
        x0, y0, _ = pose
        for b in blobs:
            color = b['color']
            x, y, w, h = b['bbox']
            if x <= 1 or x + w >= C.CAMERA_WIDTH - 1 or y + h >= C.CAMERA_HEIGHT - 1:
                continue                      # terpotong: posisinya tidak akurat
            p = pixel_to_world(x + w / 2.0, y + h, pose, 0.0)    # titik sentuh tanah
            if p is None:
                continue
            d = math.dist(p, (x0, y0))
            if d > C.MAX_RANGE:
                continue
            p = (p[0] + C.BUOY_RADIUS * (p[0] - x0) / d, p[1] + C.BUOY_RADIUS * (p[1] - y0) / d)
            near = min(self.map[color], key=lambda m: math.dist(m['p'], p), default=None)
            if near is None or math.dist(near['p'], p) > 0.22:
                self.map[color].append({'p': p, 'n': 1, 'seen': self.tick, 'miss': 0})
            else:
                k = 0.6 if d < 0.6 else 0.3
                near['p'] = tuple(a + k * (q - a) for a, q in zip(near['p'], p))
                near['n'] += 1
                near['seen'] = self.tick
        self._drop_ghosts(blobs, pose)
        for color in self.map:                # buang deteksi sesaat
            self.map[color] = [m for m in self.map[color]
                               if m['n'] >= 3 or self.tick - m['seen'] < 15]

    def _to_pixel(self, p, pose):
        """Proyeksi titik dasar balok (dunia) ke piksel; return (u, v, kedalaman) atau None."""
        bx, by, yaw = pose
        cy, sy = math.cos(yaw), math.sin(yaw)
        dx, dy = p[0] - bx, p[1] - by
        rx, ry = cy * dx + sy * dy, -sy * dx + cy * dy      # frame robot (x maju, y kiri)
        r = np.array([rx - C.CAMERA_OFFSET_X, ry - C.CAMERA_OFFSET_Y, C.BUOY_RADIUS - C.CAMERA_OFFSET_Z])
        c = _camera_to_robot_matrix().T @ r
        if c[2] < 0.15:
            return None
        return (C.CAMERA_FX * c[0] / c[2] + C.CAMERA_CX, C.CAMERA_FY * c[1] / c[2] + C.CAMERA_CY, c[2])

    def _drop_ghosts(self, blobs, pose):
        """Entri peta yang SEHARUSNYA terlihat (dalam FOV, jarak < 1.5 m) tetapi tak ada blob
        sewarna di dekat proyeksinya selama ~0.7 s adalah hantu (sisa drift odometri): dibuang."""
        for color, entries in self.map.items():
            blobs_c = [b for b in blobs if b['color'] == color]
            keep = []
            for m in entries:
                pr = self._to_pixel(m['p'], pose)
                if pr is None or m['n'] < 3 or not (40 < pr[0] < C.CAMERA_WIDTH - 40) or pr[2] > 1.5 \
                        or not (0 < pr[1] < C.CAMERA_HEIGHT - 5):
                    m['miss'] = 0
                    keep.append(m)
                    continue
                tol = 35 if pr[2] < 1.0 else 55
                seen = any(abs(b['center_px'][0] - pr[0]) < tol and abs(b['center_px'][1] - pr[1]) < tol
                           for b in blobs_c)
                m['miss'] = 0 if seen else m['miss'] + 1
                if m['miss'] <= 20:
                    keep.append(m)
            self.map[color] = keep

    def _pts(self, color):
        """Titik balok terkonfirmasi; entri ganda (galat jarak/odometri) digabung dalam radius 0.15 m.
        Tanpa ini balok yang sama tercatat 2-3 kali dan syarat 'pasangan saling terdekat' menolak gerbang asli."""
        ms = sorted((m for m in self.map[color] if m['n'] >= 3), key=lambda m: -m['n'])
        out = []   # [x, y, bobot]
        for m in ms:
            for o in out:
                if math.dist(o[:2], m['p']) < 0.15:
                    t = o[2] + m['n']
                    o[0] = (o[0] * o[2] + m['p'][0] * m['n']) / t
                    o[1] = (o[1] * o[2] + m['p'][1] * m['n']) / t
                    o[2] = t
                    break
            else:
                out.append([m['p'][0], m['p'][1], m['n']])
        return [(o[0], o[1]) for o in out]

    def _landmarks(self):
        return [p for c in self.map for p in self._pts(c)]

    # ================= tujuan: TITIK TENGAH merah-hijau =================
    def _find_gate(self, pose):
        """Return (cx, cy, arah_lintas, lebar, pasangan_asli, sisi) atau None.
        Urutan warna tidak perlu disetel: arah lintas = tegak lurus garis merah-hijau, ke depan."""
        red, green = self._pts('red'), self._pts('green')
        self.cands = []
        return self._find_pair(pose, red, green) or self._guess_from_one(pose, red, green)

    def _find_pair(self, pose, red, green):
        x, y, _ = pose
        ref = self.heading
        if self.red_side is None:
            lo, hi = 0.32, 1.0
        else:
            lo, hi = PAIR_LO * self.width, PAIR_HI * self.width
        best, score = None, 1e9
        for r in red:
            for g in green:
                width = math.dist(r, g)
                if not lo <= width <= hi:
                    continue
                if any(math.dist(r, g2) < width - 1e-6 for g2 in green) or \
                        any(math.dist(r2, g) < width - 1e-6 for r2 in red):
                    continue
                cx, cy = (r[0] + g[0]) / 2, (r[1] + g[1]) / 2
                h = math.atan2(r[0] - g[0], g[1] - r[1])      # normal garis r-g
                along_r = (x - cx) * math.cos(h) + (y - cy) * math.sin(h)
                if along_r > 0.08 or (abs(along_r) <= 0.08 and math.cos(h - ref) < 0):
                    h = wrap(h + math.pi)
                if self._skips_buoy(pose, r, g, cx, cy, h):
                    continue
                skew = abs(wrap(h - ref))
                if skew > math.radians(150) or not self._ahead(pose, cx, cy, h):
                    continue
                sc = math.dist((cx, cy), (x, y)) + 0.8 * width + 0.4 * skew
                self.cands.append((round(cx, 2), round(cy, 2), round(width, 2), round(sc, 2)))
                if sc < score:
                    side = 1.0 if wrap(math.atan2(r[1] - cy, r[0] - cx) - h) > 0 else -1.0
                    best, score = (cx, cy, h, width, True, side), sc
        return best

    def _skips_buoy(self, pose, r, g, cx, cy, h):
        """True bila ada balok LAIN (bukan pasangan ini, bukan balok gerbang yang sudah dilewati) dekat jalur
        robot -> mulut gerbang -> tengah: berarti ada gerbang lebih dekat yang belum lengkap terlihat (mis. di
        belokan, sebelah baloknya masih di luar pandangan), dan robot tidak boleh melompatinya."""
        x, y = pose[:2]
        mouth = (cx - APPROACH * math.cos(h), cy - APPROACH * math.sin(h))
        legs = ((x, y), mouth), (mouth, (cx, cy))
        for p in self._landmarks():
            if math.dist(p, r) < 0.1 or math.dist(p, g) < 0.1 or any(math.dist(p, q) < 0.3 for q in self.passed):
                continue
            if math.dist(p, (x, y)) < 0.3:       # sudah di samping robot: bukan 'di depan'
                continue
            if min(_seg_dist(p, a, b) for a, b in legs) < SKIP_CORRIDOR:
                return True
        return False

    def _guess_from_one(self, pose, red, green):
        """Hanya satu warna terlihat: tengah gerbang ada di sisi dalam balok itu."""
        x, y, _ = pose
        ref, half = self.heading, self.width / 2
        best, score = None, 1e9
        for pts, color in ((red, 'red'), (green, 'green')):
            for p in pts:
                if self.red_side is not None:      # dipelajari dari pasangan sebelumnya
                    side = self.red_side if color == 'red' else -self.red_side
                else:                              # balok di kiri robot -> tengah di kanannya
                    side = 1.0 if wrap(math.atan2(p[1] - y, p[0] - x) - ref) > 0 else -1.0
                cx = p[0] + side * half * math.sin(ref)
                cy = p[1] - side * half * math.cos(ref)
                if not self._ahead(pose, cx, cy, ref):
                    continue
                d = math.dist((cx, cy), (x, y))
                if d < score:
                    best, score = (cx, cy, ref, self.width, False, side), d
        return best

    def _ahead(self, pose, cx, cy, h):
        x, y, _ = pose
        if any(math.dist((cx, cy), q) < 0.25 for q in self.passed):
            return False
        if (cx - x) * math.cos(h) + (cy - y) * math.sin(h) < -0.05:
            return False
        off = abs(wrap(math.atan2(cy - y, cx - x) - self.heading))
        return off < math.radians(165) or math.dist((cx, cy), (x, y)) < 0.6