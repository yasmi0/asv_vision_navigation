#!/usr/bin/env python3
"""Jendela kamera + hasil deteksi (debug). Matikan dengan config.SHOW_CAMERA = False.
Kotak tebal = balok gerbang merah/hijau (gate_nav), kotak tipis = benda biru/hijau/piringan (cube_mission),
garis putus = dinding. Angka = jarak perkiraan dari robot (m). Garis abu-abu = horizon."""
import math
import os
import sys

import cv2

import config as C
from vision import pixel_to_world

WIN = 'ASV kamera'
COLORS = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 80, 0), 'disc': (255, 255, 0), 'wall': (210, 210, 210)}
NAMES = {'red': 'merah', 'green': 'hijau', 'blue': 'biru', 'disc': 'piringan', 'wall': 'dinding'}


def _label(img, text, x, y, color):
    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
    y = max(y, th + 4)
    cv2.rectangle(img, (x, y - th - 4), (x + tw + 4, y + 2), (0, 0, 0), -1)
    cv2.putText(img, text, (x + 2, y - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)


def _dist(pose, u, v):
    p = pixel_to_world(u, v, pose, 0.0)
    return None if p is None else math.hypot(p[0] - pose[0], p[1] - pose[1])


def _overlap(a, b):
    """Bagian kotak a yang tertutup kotak b (0..1)."""
    w = min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0])
    h = min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1])
    return 0.0 if w <= 0 or h <= 0 else w * h / float(max(a[2] * a[3], 1))


def render(img, det, pose, state, gates, v, w, event):
    """Gambar anotasi di salinan frame kamera."""
    out = img.copy()
    H, W = out.shape[:2]
    cv2.line(out, (0, int(C.HORIZON_ROW)), (W, int(C.HORIZON_ROW)), (130, 130, 130), 1)
    for kind, items, thick in (('shapes', det['shapes'], 1), ('blobs', det['blobs'], 2)):
        for b in items:
            x, y, bw, bh = b['bbox']
            if kind == 'shapes' and any(_overlap(b['bbox'], o['bbox']) > 0.5 for o in det['blobs'] if o['color'] == b['color']):
                continue                                  # sudah digambar sebagai bola gerbang
            col = COLORS[b['color']]
            if b['color'] == 'wall':
                yy = y + bh
                for xx in range(0, W, 16):
                    cv2.line(out, (xx, yy), (xx + 8, yy), col, 2)
                _label(out, 'dinding', 4, yy - 4, col)
                continue
            cv2.rectangle(out, (x, y), (x + bw, y + bh), col, thick)
            d = _dist(pose, x + bw / 2.0, y + bh)
            tag = NAMES[b['color']] + ('' if d is None else f' {d:.2f}m')
            _label(out, tag, x, y - 2, col)
    n = {c: sum(1 for b in det['blobs'] if b['color'] == c) for c in ('red', 'green')}
    lines = [f"state: {state}   gerbang: {gates}/{C.NUM_GATES}   event: {event}",
             f"pose: ({pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.2f})   v={v:.2f} w={w:.2f}",
             f"bola merah={n['red']} hijau={n['green']}   benda={len([b for b in det['shapes'] if b['color'] != 'wall'])}"]
    for i, t in enumerate(lines):
        _label(out, t, 4, H - 4 - 18 * (len(lines) - 1 - i), (255, 255, 255))
    return out


class Viewer:
    """Tampilkan jendela; bila tak ada layar (headless) cukup nonaktif sendiri dan beri peringatan sekali."""
    def __init__(self):
        self.ok = True
        if sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            self.ok = False
            print("[debug_view] tidak ada layar (DISPLAY kosong): jendela kamera dimatikan", file=sys.stderr)

    def show(self, *args):
        if not self.ok:
            return
        try:
            cv2.imshow(WIN, render(*args))
            cv2.waitKey(1)
        except cv2.error as e:
            self.ok = False
            print(f"[debug_view] jendela kamera dimatikan (tidak ada layar / OpenCV tanpa GUI): {e}", file=sys.stderr)

    def close(self):
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass