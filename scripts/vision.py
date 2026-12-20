#!/usr/bin/env python3
"""Deteksi visual: blob warna -> bentuk -> koordinat dunia."""
import math

import cv2
import numpy as np

import config as C


# ---------- geometri kamera ----------
def _camera_to_robot_matrix():
    """Rotasi frame kamera (x=kanan, y=bawah, z=maju) ke frame robot (x=maju, y=kiri, z=atas),
    memperhitungkan kemiringan kamera (menunduk)."""
    t = math.radians(C.CAMERA_TILT_DEG)
    ct, st = math.cos(t), math.sin(t)
    return np.array([
        [0.0, -st,  ct],    # robot-x (maju)
        [-1.0, 0.0, 0.0],   # robot-y (kiri) = -kanan kamera
        [0.0, -ct, -st],    # robot-z (atas)
    ])


def pixel_to_world(u, v, robot_pose, target_z):
    """Proyeksi piksel kamera ke bidang z = target_z (dunia). None bila sinar tidak mengenai bidang."""
    bx, by, yaw = robot_pose
    ray = np.array([(u - C.CAMERA_CX) / C.CAMERA_FX, (v - C.CAMERA_CY) / C.CAMERA_FY, 1.0])
    cam_origin = np.array([C.CAMERA_OFFSET_X, C.CAMERA_OFFSET_Y, C.CAMERA_OFFSET_Z])
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    d_world = Rz @ (_camera_to_robot_matrix() @ ray)
    o_world = np.array([bx, by, 0.0]) + Rz @ cam_origin
    if abs(d_world[2]) < 1e-6:
        return None
    t = (target_z - o_world[2]) / d_world[2]
    if t <= 0:
        return None
    hit = o_world + t * d_world
    return (float(hit[0]), float(hit[1]))


def _split_circles(m):
    """Cari bulatan pada mask gabungan lewat distance transform (paling besar dulu)."""
    m = cv2.copyMakeBorder(m, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
    out = []
    for _ in range(4):
        dt = cv2.distanceTransform(m, cv2.DIST_L2, 3)
        r = float(dt.max())
        if r < 4.0:
            break
        cy, cx = np.unravel_index(int(dt.argmax()), dt.shape)
        out.append((cx - 1, cy - 1, r))
        cv2.circle(m, (int(cx), int(cy)), int(r * 1.2) + 1, 0, -1)
    return out


def _ball_masks(hsv):
    """Mask merah (dua rentang hue digabung) dan hijau."""
    masks = {}
    for name in ('red', 'red2', 'green'):
        lo, hi = C.COLOR_RANGES[name]
        m = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        key = name.replace('2', '')
        masks[key] = m if key not in masks else cv2.bitwise_or(masks[key], m)
    return masks


def detect_blobs(img):
    """Blob merah/hijau: list dict {color, bbox, center_px, area}. Blob gabungan dipecah jadi bulatan."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    H, W = img.shape[:2]
    results = []
    for name, mask in _ball_masks(hsv).items():
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, labels, stats, cents = cv2.connectedComponentsWithStats(mask)
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area < C.MIN_BLOB_AREA:
                continue
            bx, by, bw, bh = (int(stats[i, cv2.CC_STAT_LEFT + k]) for k in range(4))
            touch = bx <= 1 or by <= 1 or bx + bw >= W - 1 or by + bh >= H - 1
            compact = 0.6 < bw / float(bh) < 1.7 and area / float(bw * bh) > 0.6
            if area >= 80 and not touch and bw < 0.5 * W and not compact:
                part = (labels[by:by + bh, bx:bx + bw] == i).astype(np.uint8) * 255
                for cx, cy, r in _split_circles(part):
                    results.append({
                        'color': name,
                        'bbox': (int(bx + cx - r), int(by + cy - r), int(2 * r), int(2 * r)),
                        'center_px': (float(bx + cx), float(by + cy)),
                        'area': int(math.pi * r * r),
                    })
                continue
            results.append({
                'color': name,
                'bbox': (bx, by, bw, bh),
                'center_px': (float(cents[i][0]), float(cents[i][1])),
                'area': area,
            })
    return results


def perceive(blobs, shape):
    """Saring blob jadi balok BULAT untuk navigasi gerbang. Bidang lebar (lantai, dinding, busur merah)
    dan bentuk tidak bulat dibuang. Blob yang menyentuh tepi gambar (terpotong) lolos tanpa uji
    bentuk supaya balok yang sangat dekat tetap terlihat."""
    H, W = shape[:2]
    out = []
    for b in blobs:
        x, y, w, h = b['bbox']
        if w > C.BG_WIDTH_FRAC * W or b['area'] > C.BG_AREA_FRAC * W * H:
            if not (x <= 1 or x + w >= W - 1):   # lebar tapi bukan karena terpotong: latar
                continue
            if w > 0.8 * W:
                continue
        touch = x <= 1 or y <= 1 or x + w >= W - 1 or y + h >= H - 1
        if not touch:
            fill = b['area'] / float(w * h)
            if not (0.6 < w / float(h) < 1.7 and fill > 0.6):
                continue
        elif b['area'] / float(w * h) < 0.45:      # busur/pita tipis yang terpotong
            continue
        out.append(b)
    return out


def detect_shapes(img):
    """Benda biru & hijau UTUH (tanpa dipecah) untuk balok foto dan bola finish, plus piringan dan dinding."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    out = []
    for name, min_area in (('blue', 15), ('green', 40)):      # bola finish kecil
        lo, hi = C.COLOR_RANGES[name]
        mask = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area >= min_area:
                out.append({'color': name, 'area': area,
                            'bbox': tuple(int(stats[i, cv2.CC_STAT_LEFT + k]) for k in range(4))})
    lo, hi = C.COLOR_RANGES['disc']
    mask = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
    for i in range(1, n):
        x, y, w, h, area = (int(a) for a in stats[i])
        if area >= 15 and w >= 2.5 * h:
            out.append({'color': 'disc', 'area': area, 'bbox': (x, y, w, h)})
    top = int(C.HORIZON_ROW) + 2
    mid = hsv[top:, hsv.shape[1] // 2 - 100:hsv.shape[1] // 2 + 100]
    grey = ((mid[:, :, 1] < 40) & (mid[:, :, 2] > 40)).mean(axis=1) > 0.6
    if grey.any():
        v = top + int(np.nonzero(grey)[0].max())
        out.append({'color': 'wall', 'area': 0, 'bbox': (0, top, hsv.shape[1], v - top + 1)})
    return out


def detect(img):
    """Return {'blobs': buoy merah/hijau (gate_nav), 'shapes': biru/hijau/piringan/dinding (cube_mission)}."""
    return {'blobs': perceive(detect_blobs(img), img.shape), 'shapes': detect_shapes(img)}