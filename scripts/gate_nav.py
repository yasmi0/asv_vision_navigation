#!/usr/bin/env python3
"""Navigasi gerbang merah-hijau: PERCEIVE -> LOCALIZE -> PLAN -> NAVIGATE.
Tujuan = titik tengah merah-hijau yang dilihat kamera. Log: nav_log.txt
  gate_map.py    : peta balok dari kamera + penentuan gerbang
  gate_plan.py   : kurva Hermite / A* ke mulut gerbang
  gate_safety.py : anti-tabrak, merayap, anti-macet"""
import math

import config as C
import planner
from gate_map import GateMapMixin
from gate_plan import GatePlanMixin, LOOKAHEAD
from gate_safety import GateSafetyMixin
from utils import Log, clip, wrap

V_NAV = 0.18
REPLAN_TICKS = 10
SEARCH_ADVANCE = 0.4
SWEEP_LIMIT = 1.1      # rad, batas sapuan dari arah perkiraan


class GateNavigator(GateMapMixin, GatePlanMixin, GateSafetyMixin):
    def __init__(self):
        self.blobs = []
        self.map = {'red': [], 'green': []}   # tiap entri {'p', 'n', 'seen', 'miss'}
        self.grid = planner.Grid()
        self.passed = []
        self.width = C.GATE_WIDTH_NOMINAL     # diperbarui dari pasangan yang terlihat
        self.red_side = None                  # +1 merah di kiri, -1 di kanan
        self.heading = None
        self.gate = None                      # (cx, cy, arah, lebar, pasangan_asli, sisi)
        self.path = []
        self.lock = False
        self.tick = 0
        self.last = None
        self.cands = []                       # kandidat gerbang (untuk log)
        self.turn_pred = 0.0                  # belokan antar dua gerbang terakhir (rad)
        # pencarian gerbang
        self.explored = 0.0
        self.sweep_dir, self.flips = 1.0, 0
        self.sweep_lim = SWEEP_LIMIT
        self.sweeping, self.recenter, self.to_center, self.cycles = False, False, False, 0
        # pengaman
        self.avoid_hold, self.avoid_dir = 0, 1.0
        self.hist, self.back = [], 0
        self.log = Log('nav_log.txt', C.DEBUG_LOG)

    def _follow(self, pose):
        """Pure pursuit mengikuti self.path."""
        x, y, yaw = pose
        i = min(range(len(self.path)), key=lambda k: math.dist(self.path[k], (x, y)))
        tgt = next((p for p in self.path[i:] if math.dist(p, (x, y)) >= LOOKAHEAD), self.path[-1])
        alpha = wrap(math.atan2(tgt[1] - y, tgt[0] - x) - yaw)
        v = V_NAV * max(0.3, math.cos(alpha))
        w = 2.0 * V_NAV * math.sin(alpha) / max(math.dist(tgt, (x, y)), 0.10)
        if abs(alpha) > 1.2:
            v, w = self._creep(0.0, 1.5 * alpha)
        return v, clip(w, C.W_MAX)

    def _check_passed(self, x, y):
        """True tepat saat robot baru melewati gerbang yang dituju."""
        if self.gate is None:
            return False
        cx, cy, h, width = self.gate[:4]
        along = (x - cx) * math.cos(h) + (y - cy) * math.sin(h)
        lat = -(x - cx) * math.sin(h) + (y - cy) * math.cos(h)
        if along <= C.GATE_PASS_ALONG:       # tunggu badan robot keluar dari celah sebelum dianggap lewat
            return False
        passed = abs(lat) < width / 2
        if passed:
            self.passed.append((cx, cy))
            self.turn_pred = clip(wrap(h - self.heading), 0.9)
            self.heading = h
            if self.gate[4]:
                self.width, self.red_side = width, self.gate[5]
        self.gate, self.path = None, []
        return passed

    def _update_gate(self, pose):
        """Cari gerbang baru, putuskan mengganti tujuan atau tidak, lalu rencanakan ulang jalur."""
        x, y, _ = pose
        new = self._find_gate(pose)
        if new is not None:
            if self.gate is None:
                self.gate = new
            else:
                old, near = self.gate, math.dist(self.gate[:2], (x, y))
                same = math.dist(new[:2], old[:2]) < (0.35 if new[4] and old[4] else 0.15)   # gerbang yang sama
                better = near > 0.3 and math.dist(new[:2], (x, y)) < near - 0.1
                if new[4] and not old[4]:
                    self.gate = new
                elif (new[4] or not old[4]) and (same or better):
                    self.gate = new
        self.path = [] if self.gate is None else self._plan(pose, self.gate)

    def _search_gate(self, pose, moved):
        """Gerbang belum terlihat: arahkan ke perkiraan arah gerbang berikutnya (arah terakhir + belokan
        antar dua gerbang terakhir) sambil maju pelan; bila gagal, sapu di tempat."""
        x, y, yaw = pose
        aim = wrap(self.heading + 0.8 * self.turn_pred)
        wall = C.WALL_INNER - 0.35
        ahead_wall = abs(x + 0.35 * math.cos(yaw)) > wall or abs(y + 0.35 * math.sin(yaw)) > wall
        if self.recenter or self.to_center:
            aim = math.atan2(-y, -x)
            if self.recenter and max(abs(x), abs(y)) < wall - 0.3:
                self.recenter = False
        if not self.sweeping and (self.explored >= SEARCH_ADVANCE or (ahead_wall and not self.recenter)):
            self.sweeping, self.to_center = True, False
        if not self.sweeping:
            err = wrap(aim - yaw)
            self.explored += moved
            v = V_NAV * 0.6 if abs(err) < 0.5 else 0.0
            return v, clip(1.5 * err, 0.9), 'cari_arah_prediksi'

        if self.sweep_dir * wrap(yaw - aim) > self.sweep_lim:
            self.sweep_dir = -self.sweep_dir
            self.flips += 1
        v, w = self._creep(0.0, 0.5 * self.sweep_dir)
        if self.flips >= 2:
            self.flips = 0
            if self.sweep_lim < 3.0:
                self.sweep_lim = 3.0
            else:
                self.sweep_lim, self.explored, self.sweeping = SWEEP_LIMIT, SEARCH_ADVANCE - 0.3, False
                self.recenter = ahead_wall or max(abs(x), abs(y)) > wall
                self.cycles += 1
                self.to_center = self.cycles % 2 == 1
        return v, w, 'sapu'

    def _write_log(self, pose, why, v, w):
        x, y, yaw = pose
        g = None if self.gate is None else tuple(round(float(a), 2) for a in self.gate[:4])
        boxes = ' '.join(f"{b['color']}={b['bbox']}" for b in self.blobs[:6])
        peta = ' '.join(f"{c[0]}({m['p'][0]:.2f},{m['p'][1]:.2f},n{m['n']})"
                        for c in self.map for m in self.map[c] if m['n'] >= 3)
        self.log.write(f"pose=({x:.2f},{y:.2f},{yaw:.2f}) {why} v={v:.2f} w={w:.2f} gate={g} "
                       f"kandidat={self.cands} PETA[{peta}] {boxes}\n")

    def step(self, pose):
        """Return (v, w, baru_lewat_gerbang)."""
        x, y, yaw = pose                      # LOCALIZE
        if self.heading is None:
            self.heading = yaw
        moved = 0.0 if self.last is None else math.dist(self.last, (x, y))
        self.last = (x, y)
        self.tick += 1

        passed = self._check_passed(x, y)
        if self.tick % REPLAN_TICKS == 1 or not self.path or passed:
            self._update_gate(pose)
        self.lock = self.gate is not None

        if self.lock:
            self.explored, self.sweep_lim, self.flips = 0.0, SWEEP_LIMIT, 0
            self.sweeping = self.recenter = self.to_center = False
            v, w = self._follow(pose)
            why = 'ikuti_jalur'
        else:
            v, w, why = self._search_gate(pose, moved)

        v, w, why = self._safety(v, w, why, pose)
        v, w, why = self._anti_stuck(pose, v, w, why)
        if self.tick % 5 == 0:
            self._write_log(pose, why, v, w)
        return v, w, passed