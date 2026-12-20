#!/usr/bin/env python3
"""Fungsi bantu kecil yang dipakai bersama."""
import math


def wrap(a):
    """Sudut ke rentang [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Log:
    """Berkas log debug; tulis diabaikan bila on=False (config.DEBUG_LOG)."""
    def __init__(self, path, on=True):
        self.f = open(path, 'w') if on else None

    def write(self, text):
        if self.f:
            self.f.write(text)
            self.f.flush()


def clip(a, lim):
    """Batasi a ke [-lim, lim]."""
    return max(-lim, min(lim, a))