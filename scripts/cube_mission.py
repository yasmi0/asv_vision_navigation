#!/usr/bin/env python3
"""Misi setelah gerbang: foto balok BIRU -> lewat BELAKANG balok biru -> foto balok HIJAU
-> parkir di 3 bola BIRU. Semua posisi diperoleh dari kamera; odometri hanya untuk gerak pendek.
  cube_percept.py : klasifikasi benda + ingatan   cube_motion.py : gerak dasar, foto, orbit
  cube_finish.py  : perkiraan finish & parkir     Log: misi_log.txt"""
import math

import config as C
from cube_finish import CubeFinishMixin
from cube_motion import CubeMotionMixin
from cube_percept import CubePerceptionMixin
from utils import Log, clip, wrap

TURN_AWAY_TICKS = 15


class CubeMission(CubePerceptionMixin, CubeMotionMixin, CubeFinishMixin):
    def __init__(self):
        self.state = 'cari_biru'
        self.state_t = 0
        self.tick = 0
        # ingatan benda
        self.cube = {'blue': None, 'green': None}
        self.balls = []                             # {'p', 'n', 't'}
        self.old_balls = []
        self.disc = None                            # (arah dunia, tick, jarak kira-kira)
        self.far_ball = None
        self.hint = None                            # perkiraan lokasi finish
        self.spots = []
        self.park = None
        # gerak
        self.orbit = None                           # (arah, sudut awal) mengitari balok biru
        self.photo_done = False
        self.green_side = None                      # +1 kiri, -1 kanan (relatif saat foto biru)
        self.turn = 1.0                             # arah putar saat mencari (+ = kiri)
        self.turned, self.last_yaw = 0.0, None
        self.hold = 0
        self.explore = None
        self.sides = {}
        self.avoid_side, self.avoid_t = 1.0, -999
        # pengaman mundur
        self.backing = 0
        self.back_cool = 0
        self.near_tick = -999
        self.wall_n = 0
        self.turn_hold = 0                          # sisa tick belok menjauh (pengganti mundur)
        self.flips = []                             # tick saat arah gerak berbalik
        self.sgn = 0
        self.no_rev = 0
        self.log = Log('misi_log.txt', C.DEBUG_LOG)
        self.handlers = {
            'cari_biru': self._do_cari, 'cari_hijau': self._do_cari,
            'dekati_biru': self._do_dekati, 'dekati_hijau': self._do_dekati,
            'belakang_biru': self._do_belakang_biru,
            'ke_finish': self._do_ke_finish,
            'cari_finish': self._do_cari_finish,
            'menuju_parkir': self._do_menuju_parkir,
            'lihat_ulang': self._do_lihat_ulang,
            'parkir': self._do_parkir,
            'luruskan': self._do_luruskan,
            'selesai': lambda *_: (0.0, 0.0, 'done'),
        }

    def _go(self, state):
        self.log.write(f"=== {self.state} -> {state} (tick {self.tick})\n")
        self.state, self.state_t = state, 0
        self.turned, self.hold, self.explore = 0.0, 0, None

    def _do_cari(self, pose, shapes, blobs, seen):
        color = 'blue' if self.state == 'cari_biru' else 'green'
        if color in seen and self.cube[color]['n'] >= 3:
            self._go('dekati_biru' if color == 'blue' else 'dekati_hijau')
            return 0.0, 0.0, None
        v, w = self._search(pose, shapes, blobs)
        return v, w, None

    def _do_dekati(self, pose, shapes, blobs, seen):
        color = 'blue' if self.state == 'dekati_biru' else 'green'
        v, w, event = self._approach_cube(pose, color, shapes, blobs)
        if self.cube[color] is None:
            self._go('cari_biru' if color == 'blue' else 'cari_hijau')
        elif event == 'photo_blue':
            self._plan_behind(pose)
            self._go('belakang_biru')
        elif event == 'photo_green':
            self.turn = 1.0
            self._plan_finish(pose)
            self._go('cari_finish' if self.hint is None else 'ke_finish')
        return v, w, event

    def _do_belakang_biru(self, pose, shapes, blobs, seen):
        v, w = self._orbit(pose, blobs, seen)
        g, swept = self.cube['green'], self.orbit_swept(pose)
        if g is not None and g['n'] >= 2 and swept >= math.radians(100):
            self._go('dekati_hijau')
        elif swept >= math.radians(150) or self.state_t > 600:
            self._go('cari_hijau' if g is None else 'dekati_hijau')
        return v, w, None

    def _do_ke_finish(self, pose, shapes, blobs, seen):
        v = w = 0.0
        seen_balls = [m for m in self.balls if m['n'] >= 3]
        mark = self._landmark()
        if len(self._fresh()) >= 3:
            self._go('cari_finish')
        elif seen_balls:
            c = (sum(m['p'][0] for m in seen_balls) / len(seen_balls),
                 sum(m['p'][1] for m in seen_balls) / len(seen_balls))
            if math.dist(c, pose[:2]) > 0.9:
                v, w = self._head_to(pose, c, shapes, blobs)
            else:
                self._go('cari_finish')
        elif mark and mark[1] > 1.0:                 # piringan terlihat: ikuti
            r = min(mark[1], 2.5)
            tgt = (pose[0] + r * math.cos(mark[0]), pose[1] + r * math.sin(mark[0]))
            v, w = self._head_to(pose, tgt, shapes, blobs)
        elif math.dist(pose[:2], self.hint) < 0.9:
            self._go('cari_finish')
        else:
            v, w = self._head_to(pose, self.hint, shapes, blobs)
        return v, w, None

    def _do_cari_finish(self, pose, shapes, blobs, seen):
        v = w = 0.0
        if len(self._fresh()) >= 3:
            self.hold += 1
            if self.hold >= 20:                 # diam sebentar, rata-ratakan posisi
                self._plan_park(pose)
                self._go('menuju_parkir')
            return v, w, None
        self.hold = 0
        near = [m for m in self.balls if m['n'] >= 3]
        disc = self.disc if self.disc and self.tick - self.disc[1] < 45 else None
        cx = sum(m['p'][0] for m in near) / len(near) if near else 0.0
        cy = sum(m['p'][1] for m in near) / len(near) if near else 0.0
        if disc and (not near or disc[2] > 1.0):       # piringan finish terlihat: datangi
            r = min(max(disc[2], 0.5), 2.5)
            tgt = (pose[0] + r * math.cos(disc[0]), pose[1] + r * math.sin(disc[0]))
            v, w = self._head_to(pose, tgt, shapes, blobs)
            self.last_yaw, self.turned = None, 0.0
        elif near and self.turned > 2 * math.pi and math.dist((cx, cy), pose[:2]) > 0.9:
            v, w = self._head_to(pose, (cx, cy), shapes, blobs)    # dekati sebagian bola
            self.last_yaw = None
        else:
            v, w = self._search(pose, shapes, blobs)
        return v, w, None

    def _do_menuju_parkir(self, pose, shapes, blobs, seen):
        if self.tick % 15 == 0 and len(self._fresh()) >= 3:
            self._plan_park(pose)              # perbarui terus dari pandangan terbaru
        if math.dist(pose[:2], self.park['pre']) < 0.12 or self.state_t > 600:
            self.old_balls, self.balls = self.balls, []   # ukur ulang dari dekat (odometri melenceng)
            self._go('lihat_ulang')
            return 0.0, 0.0, None
        v, w = self._avoid(pose, *self._goto(pose, self._via(pose, self.park['pre'])), shapes, [])
        return v, w, None

    def _do_lihat_ulang(self, pose, shapes, blobs, seen):
        v = w = 0.0
        seen_now = [m['p'] for m in self.balls if m['n'] >= 3] or self.park['balls']
        gx = sum(p[0] for p in seen_now) / len(seen_now)
        gy = sum(p[1] for p in seen_now) / len(seen_now)
        alpha = wrap(math.atan2(gy - pose[1], gx - pose[0]) - pose[2])
        if len([m for m in self._fresh() if m['n'] >= 10]) >= 3:
            self._plan_park(pose)
            self._go('parkir')
        elif self.state_t > 300:             # tetap tidak lengkap: pakai pengukuran lama
            self.balls = self.old_balls
            self._go('parkir')
        else:
            if abs(alpha) > 0.12:
                w = math.copysign(max(0.3, min(0.6, abs(1.5 * alpha))), alpha)
            if self.state_t > 45:
                v = -0.05
        return v, w, None

    def _do_parkir(self, pose, shapes, blobs, seen):
        if self.tick % 10 == 0 and len(self._fresh()) >= 3:
            self._plan_park(pose)
        g = self.park['goal']
        ahead = (g[0] - pose[0]) * math.cos(self.park['yaw']) + (g[1] - pose[1]) * math.sin(self.park['yaw'])
        if math.dist(pose[:2], g) < 0.08 or ahead < 0.03 or self.state_t > 450:
            self._go('luruskan')
            return 0.0, 0.0, None
        v, w = self._goto(pose, g, 0.09)
        return v, w, None

    def _do_luruskan(self, pose, shapes, blobs, seen):
        err = wrap(self.park['yaw'] - pose[2])
        if abs(err) < 0.1 or self.state_t > 150:
            self._go('selesai')
            return 0.0, 0.0, None
        w = clip(1.5 * err, 0.7)
        return 0.0, math.copysign(max(abs(w), 0.3), w), None

    # ================= pengaman & roda =================
    def _escape(self):
        """Hampir menabrak (balok menempel / menyenggol balok lain / dinding): TIDAK mundur, tetapi
        berbelok menjauh sambil maju pelan selama TURN_AWAY_TICKS tick."""
        self.turn_hold = TURN_AWAY_TICKS

    def _protect(self, pose, v, w, shapes, st):
        if not st.startswith('dekati'):
            if any(s['color'] in ('blue', 'green') and s['bbox'][1] + s['bbox'][3] >= C.CAMERA_HEIGHT - 1
                   and s['area'] > 0.12 * C.CAMERA_WIDTH * C.CAMERA_HEIGHT for s in shapes):
                self._escape()
        if v > 0:
            target = {'dekati_biru': 'blue', 'dekati_hijau': 'green'}.get(st)
            for key, m in self.cube.items():
                if m is None or key == target:
                    continue
                d = math.dist(m['p'], pose[:2])
                b = wrap(math.atan2(m['p'][1] - pose[1], m['p'][0] - pose[0]) - pose[2])
                if d < (0.30 if key == 'blue' else 0.27) and abs(b) < 0.7:
                    self._escape()
        near_wall = False
        if st in ('belakang_biru', 'cari_hijau', 'ke_finish', 'cari_finish', 'menuju_parkir') and v > 0:
            for s in shapes:                         # dinding < 0.25 m di depan
                if s['color'] == 'wall':
                    base = s['bbox'][1] + s['bbox'][3] - C.HORIZON_ROW
                    if base > 0 and C.CAMERA_FY * C.CAMERA_OFFSET_Z / base < 0.25:
                        near_wall = True
        self.wall_n = self.wall_n + 1 if near_wall else 0
        if self.wall_n >= 6:                         # harus terlihat 6 tick berturut-turut
            self._escape()
        if self.turn_hold > 0:
            self.turn_hold -= 1
            v, w = 0.0, 0.7 * self.turn
        if abs(w) > 0.15 and -0.02 < v < abs(w) * C.TRACK / 2.0 + 0.01:
            w = clip(w, 0.7)
            v = abs(w) * C.TRACK / 2.0 + 0.02
        elif 0.005 < abs(v) < 0.07 and abs(w) <= 0.15:
            v, w = math.copysign(0.07, v), 0.0
        return v, w

    def _limit_reversal(self, v):
        """>= 2 pembalikan arah dalam 4 detik -> dilarang mundur 3 detik (maju/diam saja)."""
        sg = 1 if v > 0.02 else (-1 if v < -0.02 else 0)
        if sg and self.sgn and sg != self.sgn:
            self.flips.append(self.tick)
        if sg:
            self.sgn = sg
        self.flips = [t for t in self.flips if self.tick - t < 120]
        if len(self.flips) >= 2:
            self.no_rev = self.tick + 90
            self.flips = []
            self.log.write(f"PEMBATAS: maju-mundur terdeteksi di {self.state}, mundur dilarang 3 detik\n")
        return 0.0 if (self.no_rev > self.tick and v < 0) else v

    def _write_log(self, pose, v, w):
        c = {k: None if m is None else tuple(round(a, 2) for a in m['p']) for k, m in self.cube.items()}
        bola = [(round(m['p'][0], 2), round(m['p'][1], 2), m['n']) for m in self.balls if m['n'] >= 3]
        self.log.write(f"pose=({pose[0]:.2f},{pose[1]:.2f},{pose[2]:.2f}) {self.state} v={v:.2f} w={w:.2f} "
                       f"balok={c} bola={bola}\n")

    # ================= langkah utama =================
    def step(self, pose, shapes, blobs):
        """Return (v, w, event). event: None | 'photo_blue' | 'photo_green' | 'done'."""
        self.tick += 1
        self.state_t += 1
        seen = self._observe(shapes, pose)
        st = self.state                                # state di awal tick (dipakai pengaman)
        v, w, event = self.handlers[st](pose, shapes, blobs, seen)

        if self.back_cool > 0 and self.backing == 0:
            self.back_cool -= 1
        v, w = self._protect(pose, v, w, shapes, st)
        v = self._limit_reversal(v)

        self.last_yaw = pose[2]
        if self.tick % 10 == 0:
            self._write_log(pose, v, w)
        return v, w, event