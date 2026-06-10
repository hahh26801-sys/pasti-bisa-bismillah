# -*- coding: utf-8 -*-
"""
inner_loop.py — Loop dalam KECEPATAN RODA (port PERSIS dari diamond_kbbc_v10.py).
JANGAN ubah perilaku ini — di sinilah letak KEHALUSAN. Metode: FF (garis 2-titik) +
PID kecil + LPF + (opsi) K_SYNC/kickstart/turn-boost (semua default OFF) +
(opsi) kompensasi baterai. State PID disimpan di instance.
"""
import math
from . import config as C
from .kbbc import feed_forward_R, feed_forward_L


class InnerLoop:
    def __init__(self):
        self.integral_R = 0.0
        self.integral_L = 0.0
        self.prev_omR = 0.0
        self.prev_omL = 0.0
        self.omR_lpf = 0.0
        self.omL_lpf = 0.0

    @staticmethod
    def _kickstart(thr, om_ref, om_meas, dead):
        if not C.USE_KICKSTART:
            return thr
        if abs(om_ref) > C.OM_STALL and abs(om_meas) < C.OM_STALL:
            s = 1.0 if om_ref >= 0 else -1.0
            if abs(thr) < dead + C.KICK_MARGIN:
                return s * (dead + C.KICK_MARGIN)
        return thr

    def step(self, omR_ref, omL_ref, vR_ref, vL_ref, eth, w_cmd,
             omR_raw, omL_raw, v_batt):
        """Satu langkah inner-loop. Kembalikan (thr_R, thr_L, omR_lpf, omL_lpf)."""
        # LPF kecepatan terukur
        self.omR_lpf = C.LPF_A * self.omR_lpf + (1 - C.LPF_A) * omR_raw
        self.omL_lpf = C.LPF_A * self.omL_lpf + (1 - C.LPF_A) * omL_raw

        # Feed-forward (garis 2-titik)
        ff_R = feed_forward_R(abs(vR_ref)) * (1.0 if vR_ref >= 0 else -1.0)
        ff_L = feed_forward_L(abs(vL_ref)) * (1.0 if vL_ref >= 0 else -1.0)

        # (OPSI) kompensasi baterai — default OFF (lihat config + PANDUAN soal V_cal)
        if C.USE_BATTERY_COMP and v_batt > 1.0:
            comp = C.V_REF_COMP / v_batt
            ff_R *= comp
            ff_L *= comp

        err_R = omR_ref - self.omR_lpf
        err_L = omL_ref - self.omL_lpf
        der_R = -(self.omR_lpf - self.prev_omR) / C.DT
        der_L = -(self.omL_lpf - self.prev_omL) / C.DT

        # Anti-windup: integrasi hanya jika throttle tak saturasi
        thr_R_t = ff_R + C.KP * err_R + C.KI * self.integral_R + C.KD * der_R
        thr_L_t = ff_L + C.KP * err_L + C.KI * self.integral_L + C.KD * der_L
        if -1.0 < thr_R_t < 1.0:
            self.integral_R += err_R * C.DT
            self.integral_R = max(-C.I_MAX, min(C.I_MAX, self.integral_R))
        if -1.0 < thr_L_t < 1.0:
            self.integral_L += err_L * C.DT
            self.integral_L = max(-C.I_MAX, min(C.I_MAX, self.integral_L))

        thr_R = ff_R + C.KP * err_R + C.KI * self.integral_R + C.KD * der_R
        thr_L = ff_L + C.KP * err_L + C.KI * self.integral_L + C.KD * der_L

        # K_SYNC (sinkron roda di sisi lurus; default 0 -> nihil)
        if abs(math.degrees(eth)) < C.SYNC_ETH_DEG and C.K_SYNC != 0.0:
            sync = C.K_SYNC * (self.omR_lpf - self.omL_lpf)
            thr_R -= sync
            thr_L += sync

        # kickstart (default OFF)
        thr_R = self._kickstart(thr_R, omR_ref, self.omR_lpf, C.DEAD_R)
        thr_L = self._kickstart(thr_L, omL_ref, self.omL_lpf, C.DEAD_L)

        # turn-boost (default OFF)
        if C.USE_TURN_BOOST:
            boost = C.TURN_BOOST_MAX * min(abs(eth) / math.radians(C.TURN_BOOST_ETH_DEG), 1.0)
            if w_cmd > 0:
                thr_R += boost
            elif w_cmd < 0:
                thr_L += boost

        # clamp (izinkan negatif untuk turn-in-place di sudut)
        thr_R = max(-1.0, min(1.0, thr_R))
        thr_L = max(-1.0, min(1.0, thr_L))

        self.prev_omR, self.prev_omL = self.omR_lpf, self.omL_lpf
        return thr_R, thr_L, self.omR_lpf, self.omL_lpf
