#!/usr/bin/env python3
"""Persepsi misi foto & finish: klasifikasi benda biru/hijau + ingatan balok, bola, piringan."""
import math

import config as C
from utils import wrap
from vision import pixel_to_world


def locate(s, pose):
    """Titik dasar terdekat sebuah blob: (jarak_depan, sudut, (x, y) dunia) atau None."""
    x, y, w, h = s['bbox']
    vb = y + h
    if vb >= C.CAMERA_HEIGHT - 1 or vb - C.HORIZON_ROW < 3:
        return None
    rel = pixel_to_world(x + w / 2.0, vb, (0.0, 0.0, 0.0), 0.0)
    if rel is None:
        return None
    rx, ry = rel
    c, sn = math.cos(pose[2]), math.sin(pose[2])
    return rx, math.atan2(ry, rx), (pose[0] + c * rx - sn * ry, pose[1] + sn * rx + c * ry)


def classify(s, pose):
    """'cube' (balok), 'ball' (bola finish biru), atau None. Return (jenis, lokasi)."""
    if s['color'] in ('disc', 'wall'):
        return None, None
    x, _, w, h = s['bbox']
    loc = locate(s, pose)
    if loc is None:
        return None, None
    depth = loc[0] - C.CAMERA_OFFSET_X
    width = w * depth / C.CAMERA_FX                 # lebar nyata (m)
    fill = s['area'] / float(w * h)
    side = x <= 1 or x + w >= C.CAMERA_WIDTH - 1    # terpotong tepi kiri/kanan
    asp = w / float(h)
    if width >= C.CUBE_MIN_WIDTH and fill >= (0.8 if side else 0.72) and (side or asp >= 1.3):
        return ('cube', loc) if loc[0] <= C.CUBE_MAX_RANGE else (None, None)
    if (s['color'] == 'blue' and not side and 0.7 <= asp <= 1.4 and fill >= 0.62
            and width < C.CUBE_MIN_WIDTH and loc[0] <= 6.0):
        return 'ball', loc
    return None, None

class CubePerceptionMixin:
    def _observe(self, shapes, pose):
        """Perbarui ingatan balok/bola/piringan. Return {warna: (luas, lokasi, bentuk)} balok yang terlihat."""
        seen = {}
        for s in shapes:
            kind, loc = classify(s, pose)
            if kind == 'cube':
                if s['color'] not in seen or s['area'] > seen[s['color']][0]:
                    seen[s['color']] = (s['area'], loc, s)
            elif kind == 'ball':
                self._add_ball(loc, pose)
        self.balls = [m for m in self.balls if self.tick - m['t'] <= 90]
        self._update_disc(shapes, pose)
        self._fallback_target(shapes, pose, seen)
        if 'green' in seen and self.cube['blue'] is not None:
            if math.dist(seen['green'][1][2], self.cube['blue']['p']) > C.GREEN_NEAR_BLUE:
                del seen['green']
        self._remember_cubes(seen, pose)
        return seen

    def _add_ball(self, loc, pose):
        _, bearing, p = loc
        if loc[0] > C.FINISH_MAX_RANGE:           # jauh: posisinya kasar, pakai arahnya saja
            self.far_ball = (wrap(pose[2] + bearing), self.tick, loc[0])
            return
        d = max(math.dist(p, pose[:2]), 1e-3)
        p = (p[0] + C.FINISH_BUOY_RADIUS * (p[0] - pose[0]) / d,
             p[1] + C.FINISH_BUOY_RADIUS * (p[1] - pose[1]) / d)
        if any(c is not None and math.dist(c['p'], p) < 0.55 for c in self.cube.values()):
            return
        near = min(self.balls, key=lambda m: math.dist(m['p'], p), default=None)
        if near is None or math.dist(near['p'], p) > 0.18:     # jarak antar bola 0.30 m
            self.balls.append({'p': p, 'n': 1, 't': self.tick})
        else:
            near['p'] = tuple(a + 0.25 * (q - a) for a, q in zip(near['p'], p))
            near['n'] += 1
            near['t'] = self.tick

    def _update_disc(self, shapes, pose):
        discs = [s for s in shapes if s['color'] == 'disc']
        if not discs:
            return
        x, y, w, h = max(discs, key=lambda s: s['area'])['bbox']
        base = y + h - C.HORIZON_ROW
        if base > 1:
            bearing = math.atan2(-(x + w / 2.0 - C.CAMERA_CX), C.CAMERA_FX)
            self.disc = (wrap(pose[2] + bearing), self.tick, C.CAMERA_FY * C.CAMERA_OFFSET_Z / base)

    def _fallback_target(self, shapes, pose, seen):
        """Saat mengejar balok, bentuk yang agak 'jelek' (sisi gelap tak terdeteksi) tetap dipakai."""
        want = {'dekati_biru': 'blue', 'dekati_hijau': 'green', 'cari_hijau': 'green'}.get(self.state)
        if not want:
            return
        for s in shapes:
            if s['color'] != want:
                continue
            x, y, w, h = s['bbox']
            if y + h >= C.CAMERA_HEIGHT - 1 and s['area'] > 0.04 * C.CAMERA_WIDTH * C.CAMERA_HEIGHT:
                self.near_tick = self.tick
        if want in seen:
            return
        cand = None
        for s in shapes:
            if s['color'] != want or s['area'] < 150:
                continue
            x, y, w, h = s['bbox']
            loc = locate(s, pose)
            if loc is None or loc[0] > 2.5 or w < 1.1 * h:
                continue
            if w * (loc[0] - C.CAMERA_OFFSET_X) / C.CAMERA_FX < 0.12:
                continue
            if cand is None or s['area'] > cand[0]:
                cand = (s['area'], loc, s)
        if cand:
            seen[want] = cand

    def _remember_cubes(self, seen, pose):
        for color, (_, loc, _) in seen.items():
            depth, bearing, p = loc
            half = (C.BLUE_CUBE_SIZE if color == 'blue' else C.GREEN_CUBE_SIZE)[1] / 2.0
            d = max(math.dist(p, pose[:2]), 1e-3)
            c = (p[0] + half * (p[0] - pose[0]) / d, p[1] + half * (p[1] - pose[1]) / d)
            old = self.cube[color]
            if old is not None and color == 'blue' and self.photo_done and math.dist(old['p'], c) > 0.6:
                continue                              # benda biru lain, bukan balok yang tadi
            if old is None or math.dist(old['p'], c) > 0.6:
                self.cube[color] = {'p': c, 'n': 1, 't': self.tick}
            else:
                old['p'] = tuple(a + 0.3 * (q - a) for a, q in zip(old['p'], c))
                old['n'] += 1
                old['t'] = self.tick
            self.cube[color].update(depth=depth, bearing=bearing)