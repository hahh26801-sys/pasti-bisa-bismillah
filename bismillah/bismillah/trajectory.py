# -*- coding: utf-8 -*-
"""
trajectory.py — Belah-ketupat jurnal (Eq.40). Port PERSIS dari diamond_kbbc_v10.py.
Heading piecewise per sisi (hindari atan2(0,0) di sudut). vr -> 0 di sudut. wr = 0.
"""
import math
from . import config as C


class DiamondTrajectory:
    # Heading konstan tiap sisi (rad): (k,0)->(0,k)->(-k,0)->(0,-k)->(k,0)
    EDGE_HEADINGS = [
        math.radians(135),  # sisi 0
        math.radians(225),  # sisi 1
        math.radians(315),  # sisi 2
        math.radians(45),   # sisi 3
    ]

    def __init__(self, k=None, v_edge_max=None):
        self.k = C.K_DIAMOND if k is None else k
        v = C.V_EDGE_MAX if v_edge_max is None else v_edge_max
        self.w = v / (self.k * math.sqrt(2))     # rate parameter
        self.period = 2.0 * math.pi / self.w
        self.v_edge_max = v

    def get_state(self, t):
        wt = self.w * t
        c = math.cos(wt); s = math.sin(wt)
        sc = 1.0 if c >= 0 else -1.0
        ss = 1.0 if s >= 0 else -1.0
        xr = self.k * sc * c * c
        yr = self.k * ss * s * s

        dxr = -self.k * self.w * sc * math.sin(2 * wt)
        dyr = self.k * self.w * ss * math.sin(2 * wt)
        vr = math.sqrt(dxr * dxr + dyr * dyr)     # -> 0 di sudut

        phase = (t % self.period) / self.period   # 0..1
        edge = int(phase * 4) % 4
        thr = self.EDGE_HEADINGS[edge]
        if C.USE_AIM_OFF:                          # over-turn ke dalam (lawan drift caster)
            thr += math.radians(C.AIM_OFF_DEG[edge])

        wr = 0.0   # belok 90° di sudut ditangani K_direct di KBBC
        return xr, yr, thr, vr, wr

    def corner_times(self):
        T = self.period
        return [0, T / 4, T / 2, 3 * T / 4]

    def start_state(self):
        """State t=0 untuk init odometry (Option B): (k, 0, 135°)."""
        return self.k, 0.0, self.EDGE_HEADINGS[0]
