# -*- coding: utf-8 -*-
"""
kbbc.py — KBBC (Kanayama backstepping) + K_direct, inverse kinematics, feed-forward.
Port PERSIS dari diamond_kbbc_v10.py.
  KBBC.compute  : Eq.30 (error posture) + Eq.31 (v,ω) + K_direct·eθ (untuk sudut vr→0)
  inverse_kinematics : v,ω -> (ωR,ωL [rad/s], vR,vL [m/s])
  feed_forward_R/L   : garis 2-titik (kecepatan roda m/s -> throttle)
"""
import math
from . import config as C

# ── Feed-forward garis: throttle = intercept + slope * v_roda (m/s) ──
def feed_forward_R(v):
    return C.FF_INTERCEPT_R + C.FF_SLOPE_R * v if v > 0.01 else 0.0


def feed_forward_L(v):
    return C.FF_INTERCEPT_L + C.FF_SLOPE_L * v if v > 0.01 else 0.0


def inverse_kinematics(v, w):
    vR = v + w * C.L_HALF
    vL = v - w * C.L_HALF
    return vR / C.R_WHEEL, vL / C.R_WHEEL, vR, vL


class KBBC:
    def __init__(self, Kx=None, Ky=None, Kth=None, Kdirect=None):
        self.Kx = C.KX if Kx is None else Kx
        self.Ky = C.KY if Ky is None else Ky
        self.Kth = C.KTH if Kth is None else Kth
        self.Kdirect = C.K_DIRECT if Kdirect is None else Kdirect

    def compute(self, xr, yr, thr, vr, wr, x, y, th):
        # Eq.30 error posture (frame robot)
        dx = xr - x
        dy = yr - y
        ex = math.cos(th) * dx + math.sin(th) * dy
        ey = -math.sin(th) * dx + math.cos(th) * dy
        eth = math.atan2(math.sin(thr - th), math.cos(thr - th))

        # Eq.31 + K_direct
        v_cmd = vr * math.cos(eth) + self.Kx * ex
        w_cmd = wr + vr * (self.Ky * ey + self.Kth * math.sin(eth)) + self.Kdirect * eth
        return v_cmd, w_cmd, ex, ey, eth
