#!/usr/bin/env python3
"""Gerak dasar misi foto: menuju titik, titik antara, hindari, cari, dekati-foto, mengitari balok."""
import math

import config as C
from cube_percept import classify
from utils import clip, wrap


class CubeMotionMixin:
    def _goto(self, pose, target, v_max=0.16):
        x, y, yaw = pose
        d = math.dist((x, y), target)
        alpha = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
        if abs(alpha) > 0.6:
            return C.PIVOT_CREEP, clip(1.8 * alpha, 0.8)
        v = min(v_max, 0.05 + 0.5 * d) * max(0.4, math.cos(alpha))
        return v, clip(2.0 * alpha, 1.0)

    def _via(self, pose, target):
        """Titik antara bila garis lurus ke target menabrak balok/bola yang sudah diketahui."""
        x, y = pose[:2]
        obs = [(k, m['p'], 0.45 if k == 'blue' else 0.38) for k, m in self.cube.items() if m is not None]
        if self.state != 'parkir':
            obs += [(i, m['p'], 0.24) for i, m in enumerate(self.balls) if m['n'] >= 5]
        dx, dy = target[0] - x, target[1] - y
        L = math.hypot(dx, dy)
        if L < 0.05:
            return target
        ux, uy = dx / L, dy / L
        block = None
        for key, (ox, oy), r in obs:
            along = (ox - x) * ux + (oy - y) * uy
            lat = -(ox - x) * uy + (oy - y) * ux            # + = rintangan di kiri garis
            if 0.0 < along < L and abs(lat) < r and math.dist((ox, oy), target) > r - 0.05:
                if block is None or along < block[0]:
                    block = (along, key, ox, oy, r, lat)
        if block is None:
            return target
        _, key, ox, oy, r, lat = block
        side = self.sides.setdefault((self.state, key), -1.0 if lat >= 0 else 1.0)   # tetap satu sisi
        return (ox - side * uy * (r + 0.12), oy + side * ux * (r + 0.12))

    def _avoid(self, pose, v, w, shapes, blobs, target_color=None):
        """Jauhi bola gerbang / balok lain yang tepat di depan dan dekat."""
        worst = None
        items = [b for b in blobs if b['color'] in ('red', 'green')]
        items += [s for s in shapes if classify(s, pose)[0] and s['color'] != target_color]
        for b in items:
            x, y, bw, bh = b['bbox']
            if b['color'] == target_color and bw > 1.3 * bh:
                continue
            base = y + bh - C.HORIZON_ROW
            if base <= 3:
                continue
            d = C.CAMERA_FY * C.CAMERA_OFFSET_Z / base + C.CAMERA_OFFSET_X
            if d > 0.42:
                continue
            left = (x - C.CAMERA_CX) * (d - C.CAMERA_OFFSET_X) / C.CAMERA_FX
            right = (x + bw - C.CAMERA_CX) * (d - C.CAMERA_OFFSET_X) / C.CAMERA_FX
            if right < -0.15 or left > 0.15:
                continue
            if worst is None or d < worst[0]:
                worst = (d, (left + right) / 2.0)
        if worst:
            side = 1.0 if worst[1] >= 0 else -1.0
            if self.tick - self.avoid_t <= 20:
                side = self.avoid_side
            self.avoid_side, self.avoid_t = side, self.tick
            w = clip(0.4 * w + 0.8 * side, C.W_MAX)
            v = min(v, 0.05)
        return v, w

    def _head_to(self, pose, tgt, shapes, blobs):
        return self._avoid(pose, *self._goto(pose, self._via(pose, tgt)), shapes, blobs)

    def _search(self, pose, shapes, blobs):
        """Putar mencari; satu putaran penuh gagal -> maju 0.8 m ke arah tengah arena (atau titik pandang finish)."""
        x, y, yaw = pose
        if self.explore is not None:
            if math.dist((x, y), self.explore) < 0.15:
                self.explore, self.turned = None, 0.0
            else:
                return self._head_to(pose, self.explore, shapes, blobs)
        if self.last_yaw is not None:
            self.turned += abs(wrap(yaw - self.last_yaw))
        if self.turned > 2 * math.pi + 0.3:
            if self.state == 'cari_finish' and self.spots:      # titik pandang di sekitar perkiraan finish
                self.explore = self.spots.pop(0)
                self.spots.append(self.explore)
                self.turned = 0.0
            else:                                               # maju 0.8 m ke arah tengah arena
                d = math.hypot(x, y)
                ux, uy = (-x / d, -y / d) if d > 0.5 else (math.cos(yaw), math.sin(yaw))
                self.explore = (x + 0.8 * ux, y + 0.8 * uy)
        return C.PIVOT_CREEP, 0.5 * self.turn

    # ================= foto =================
    def _approach_cube(self, pose, color, shapes, blobs):
        """Dekati balok sampai jarak & arah tepat, diam sebentar, lalu minta foto. Return (v, w, event)."""
        m = self.cube[color]
        age = self.tick - m['t']
        if age > 300:                                  # hilang 10 detik: cari lagi
            self.cube[color] = None
            return 0.0, 0.0, None
        if self.tick - self.near_tick <= 3 and self.back_cool == 0:   # terlalu dekat (dasar balok keluar gambar)
            self.backing, self.back_cool = 25, 120                    # mundur lurus 25 tick SEKALI, lalu jeda
        if self.backing > 0:
            self.backing -= 1
            return -0.07, 0.0, None
        if age > 5:                                    # sesaat tak terlihat
            self.hold = 0
            if math.dist(m['p'], pose[:2]) > 0.8:
                v, w = self._head_to(pose, m['p'], shapes, blobs)
                return v, w, None
            alpha = wrap(math.atan2(m['p'][1] - pose[1], m['p'][0] - pose[0]) - pose[2])
            return C.PIVOT_CREEP, clip(1.5 * alpha, 0.6), None      # hanya menoleh, tidak maju-mundur
        err, b = m['depth'] - C.PHOTO_DISTANCE, m['bearing']
        if color == 'green' and err > 0.25 and self.cube['blue'] is not None:
            via = self._via(pose, m['p'])
            if via != m['p']:
                v, w = self._avoid(pose, *self._goto(pose, via), shapes, blobs, color)
                return v, w, None
        centered = abs(err) < C.PHOTO_TOL_DIST and abs(b) < C.PHOTO_TOL_BEARING
        if self.state_t > 900 and abs(b) < 0.25 and abs(err) < 0.3:
            centered = True
            self.hold = max(self.hold, C.PHOTO_HOLD_TICKS - 1)
        if centered:
            self.hold += 1                             # diam sebentar supaya foto tajam
            if self.hold >= C.PHOTO_HOLD_TICKS:
                return 0.0, 0.0, 'photo_' + color
            return 0.0, 0.0, None
        self.hold = 0
        w = clip(1.8 * b, 0.8)
        if abs(b) >= C.PHOTO_TOL_BEARING and abs(w) < 0.3:
            w = math.copysign(0.3, b)
        if abs(b) > 0.35:
            v = C.PIVOT_CREEP if err > 0 else 0.0
        elif abs(err) < C.PHOTO_TOL_DIST:
            v = 0.0
        else:
            v = max(-0.08, min(0.16, 0.6 * err))
            v = math.copysign(max(abs(v), 0.05), v)
        if err > 0.15:
            v, w = self._avoid(pose, v, w, shapes, blobs, color)
        return v, w, None

    def _plan_behind(self, pose):
        """Memutari balok biru dengan 3 langkah 50 derajat sampai berada di sisi seberang."""
        cx, cy = self.cube['blue']['p']
        d = math.dist((cx, cy), pose[:2])
        lx, ly = -(cy - pose[1]) / d, (cx - pose[0]) / d    # kiri dari arah pandang saat foto
        g = self.cube['green']
        if g is not None:
            self.green_side = 1.0 if (g['p'][0] - cx) * lx + (g['p'][1] - cy) * ly > 0 else -1.0
        if C.BLUE_BYPASS == 'kanan':
            s = -1.0
        elif C.BLUE_BYPASS == 'kiri':
            s = 1.0
        else:                                               # auto: ujung yang jauh dari balok hijau
            s = -(self.green_side or 1.0)
        self.turn = -s                                      # balok hijau ada di sisi seberang
        th0 = math.atan2(pose[1] - cy, pose[0] - cx)
        self.orbit = (s, th0)                               # arah & sudut awal di sekeliling balok biru
        self.photo_done = True

    def orbit_swept(self, pose):
        """Sudut (rad) yang sudah ditempuh mengitari balok biru sejak foto, + = searah rencana."""
        s, th0 = self.orbit
        cx, cy = self.cube['blue']['p']
        return s * wrap(th0 - math.atan2(pose[1] - cy, pose[0] - cx))

    def _orbit(self, pose, blobs, seen):
        """Mengitari balok biru dalam SATU lengkung mulus (tanpa berhenti/menoleh per titik): target pure-pursuit
        selalu ORBIT_R di sekeliling balok, ORBIT_LOOKAHEAD rad di depan robot, dihitung ulang tiap tick."""
        s, _ = self.orbit
        cx, cy = self.cube['blue']['p']
        th = math.atan2(pose[1] - cy, pose[0] - cx) - s * C.ORBIT_LOOKAHEAD
        tx, ty = cx + C.ORBIT_R * math.cos(th), cy + C.ORBIT_R * math.sin(th)
        alpha = wrap(math.atan2(ty - pose[1], tx - pose[0]) - pose[2])
        w = clip(C.ORBIT_GAIN * alpha, 0.8)
        v = max(C.ORBIT_SPEED * max(0.3, math.cos(alpha)), abs(w) * C.TRACK / 2.0 + 0.02)
        return self._avoid(pose, v, w, [], blobs)