#!/usr/bin/env python3
"""Pengaman navigasi gerbang: jarak blob, anti-tabrak, merayap saat berputar, anti-macet."""
import math

import config as C
from utils import clip, wrap
from vision import pixel_to_world

SAFE_D = 0.55          # m: mulai waspada pada balok sedekat ini
ROBOT_HALF = 0.112


def _blob_distance(b):
    """Jarak ke dasar blob dari baris pikselnya (horizon + tinggi kamera).
    0.15 bila dasar keluar gambar (menempel), 9.0 bila di atas/dekat horizon."""
    _, y, _, h = b['bbox']
    vb = y + h
    if vb >= C.CAMERA_HEIGHT - 1:
        return 0.15
    base = vb - C.HORIZON_ROW
    return C.CAMERA_FY * C.CAMERA_OFFSET_Z / base if base > 3 else 9.0

class GateSafetyMixin:
    def _clear_ahead(self, dmax=0.6):
        """True bila tidak ada blob balok dalam jarak dmax di depan (aman merayap maju sambil berbelok)."""
        return all(_blob_distance(b) >= dmax for b in self.blobs)

    def _creep(self, v, w):
        """Pivot murni (v=0) diganti belokan lengkung dengan maju pelan bila depan bebas: roda tidak perlu
        berputar mundur melawan gesekan, robot lebih mudah 'lepas' saat berbelok."""
        if C.PIVOT_CREEP > 0 and abs(v) < 0.02 and abs(w) > 0.1 and self._clear_ahead():
            return min(0.14, abs(w) * C.TRACK / 2.0 + C.PIVOT_CREEP), w
        return v, w

    def _is_gate_buoy(self, b, gate_buoys, pose):
        """Apakah blob b salah satu balok gerbang yang dituju (cek posisi dunia, lalu piksel)."""
        if not gate_buoys:
            return False
        x, _, bw, bh = b['bbox']
        vb = b['bbox'][1] + bh
        p = pixel_to_world(x + bw / 2.0, vb, pose, 0.0)
        if p is not None and any(math.dist(p, q) < 0.15 for q in gate_buoys):
            return True
        tol_u = 90 if (x <= 1 or x + bw >= C.CAMERA_WIDTH - 1) else 50
        for q in gate_buoys:
            pr = self._to_pixel(q, pose)
            if pr is not None and abs(b['center_px'][0] - pr[0]) < tol_u and abs(vb - pr[1]) < 50:
                return True
        return False

    def _safety(self, v, w, why, pose):
        """Berlaku di atas rencana apa pun: jangan menabrak balok yang terlihat. Jarak dihitung langsung
        dari baris piksel dasar balok, tanpa bergantung pada peta atau pemasangan gerbang."""
        gate_buoys = self._gate_buoys() if self.gate is not None else []
        worst = None                       # (jarak, lateral, balok_gerbang?)
        need = ROBOT_HALF
        for b in self.blobs:
            x, _, bw, _ = b['bbox']
            d = _blob_distance(b)
            if d > SAFE_D:
                continue
            lat = ((x + bw / 2.0) - C.CAMERA_CX) * d / C.CAMERA_FX     # + = kanan robot
            need = ROBOT_HALF + min(bw * d / C.CAMERA_FX / 2.0, 0.06)
            if abs(lat) < need and (worst is None or d < worst[0]):
                worst = (d, lat, self._is_gate_buoy(b, gate_buoys, pose))
        if worst is None:
            if self.avoid_hold > 0:
                self.avoid_hold -= 1
                w = clip(0.5 * w + self.avoid_dir * 0.6, C.W_MAX)
                return min(v, 0.10), w, 'HINDARI_' + why
            return v, w, why
        d, lat, is_gate = worst
        if is_gate:
            v = max(0.05, min(v, 0.06 + 0.3 * (d - 0.2)))
            w = clip(w + (1.0 if lat >= 0 else -1.0) * 0.5 * (need - abs(lat)) / need, C.W_MAX)
            return v, w, 'PELAN_' + why
        away = 1.0 if lat >= 0 else -1.0            # balok di kanan -> belok kiri (w positif)
        self.avoid_hold, self.avoid_dir = 8, away
        push = min(1.0, 0.35 + (SAFE_D - d))
        w = clip(0.5 * w + away * 1.2 * push, C.W_MAX)
        v = 0.0 if d < 0.2 else min(v, 0.04 + 0.3 * (d - 0.2))
        return v, w, 'HINDARI_' + why

    def _anti_stuck(self, pose, v, w, why):
        """Diam 2 detik (tak bergerak & tak berputar) padahal ada tujuan -> mundur sebentar lalu rencana ulang."""
        x, y, yaw = pose
        self.hist = (self.hist + [(x, y, yaw)])[-60:]
        if self.back > 0:
            self.back -= 1
            if self.back == 0:
                self.path, self.hist = [], []
            return -0.08, 0.0, 'mundur'
        if len(self.hist) == 60 and self.gate is not None:
            moved60 = math.dist(self.hist[0][:2], self.hist[-1][:2])
            turned60 = max(abs(wrap(h[2] - self.hist[0][2])) for h in self.hist)
            if moved60 < 0.03 and turned60 < 0.12:
                rear = [(x - d * math.cos(yaw), y - d * math.sin(yaw)) for d in (0.2, 0.3, 0.4)]
                if all(math.dist(r, p) > 0.28 for r in rear for p in self._landmarks()):
                    self.back = 35
                else:
                    self.hist = []
        return v, w, why