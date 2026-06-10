#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
kalibrasi_ff_rampdown.py — KALIBRASI FF "RAMP-DOWN" (standalone, BUKAN node ROS 2).

BEDA dari kalibrasi_ff.py biasa:
  Skrip biasa mengukur tiap throttle DARI DIAM -> tak bisa di bawah dead zone statis
  (kiri ~0.32) -> semua titik di kecepatan TINGGI -> intercept salah-rendah -> stall.

  Ramp-down: roda di-KICKSTART dulu (throttle tinggi mematahkan gesekan statis), lalu
  throttle DITURUNKAN bertahap TANPA berhenti (roda tetap bergerak = KINETIK). Ini
  menangkap rentang kecepatan RENDAH yg sebenarnya dipakai diamond -> intercept BENAR.

Hasil: FF dgn intercept dekat ambang kinetik (spt FF lama yg jalan) + V_cal utk comp.

Jalankan (baterai PENUH / level yg kamu mau, robot di lantai, ruang ~1.3 m di DEPAN):
    python3 kalibrasi_ff_rampdown.py

CATATAN: dgn roda asimetris, robot bisa sedikit MENYEROK saat maju 0.9m — pastikan
ruang agak lega ke samping juga. Lantai jangan licin.
"""
import time
import math

# ╔══════════════ PARAMETER (samakan dgn config.py) ══════════════╗
PIN_KANAN = 12
PIN_KIRI  = 36
PCA_ADDR  = 0x60
INA219_ADDR = 0x41
PPR       = 20
R_WHEEL   = 0.0328
M_PER_PULSE = 2 * math.pi * R_WHEEL / PPR

# Throttle MENURUN (kickstart di titik pertama yg tinggi, lalu turun ke ambang kinetik)
THROTTLES_DOWN = [0.44, 0.39, 0.34, 0.30, 0.27]
SETTLE_DIST  = 0.07    # m — jarak penyesuaian setelah ganti throttle (dibuang)
MEASURE_DIST = 0.11    # m — jarak diukur
KICK_S       = 0.5     # detik kickstart awal (di throttle pertama, dari diam)
MAX_SEG_S    = 4.0
SAVE_PATH    = "/ta_jetbot_ws/bismillah/kalibrasi_ff_rampdown_hasil.txt"
# ╚════════════════════════════════════════════════════════════════╝

import board
from adafruit_motorkit import MotorKit
try:
    from adafruit_ina219 import INA219
    HAS_INA = True
except Exception:
    HAS_INA = False
import Jetson.GPIO as GPIO
try:
    import numpy as np
    HAS_NP = True
except Exception:
    HAS_NP = False

_cnt_R = 0
_cnt_L = 0


def _cb_R(ch):
    global _cnt_R
    _cnt_R += 1


def _cb_L(ch):
    global _cnt_L
    _cnt_L += 1


def avg_count():
    return (_cnt_R + _cnt_L) / 2.0


def hw_reset():
    try:
        import smbus
        bus = smbus.SMBus(1)
        for ch in range(16):
            base = 0x06 + ch * 4
            for r in range(4):
                bus.write_byte_data(PCA_ADDR, base + r, 0x00)
        bus.close()
    except Exception:
        pass
    time.sleep(0.15)


def setup_gpio():
    GPIO.setwarnings(False)
    try:
        GPIO.cleanup()
    except Exception:
        pass
    time.sleep(0.1)
    GPIO.setmode(GPIO.BOARD)
    GPIO.setup(PIN_KANAN, GPIO.IN)
    GPIO.setup(PIN_KIRI, GPIO.IN)
    GPIO.add_event_detect(PIN_KANAN, GPIO.FALLING, callback=_cb_R, bouncetime=2)
    GPIO.add_event_detect(PIN_KIRI, GPIO.FALLING, callback=_cb_L, bouncetime=2)
    print("[gpio] OK  KANAN=PIN%d  KIRI=PIN%d" % (PIN_KANAN, PIN_KIRI))


def linfit(xs, ys):
    if HAS_NP:
        slope, intercept = np.polyfit(np.array(xs), np.array(ys), 1)
        pred = [slope * x + intercept for x in xs]
        ss_res = sum((y - p) ** 2 for y, p in zip(ys, pred))
        ss_tot = sum((y - (sum(ys) / len(ys))) ** 2 for y in ys)
        r2 = 1 - ss_res / ss_tot if ss_tot > 0 else 0.0
        return float(slope), float(intercept), float(r2)
    n = len(xs)
    sx = sum(xs); sy = sum(ys)
    sxx = sum(x * x for x in xs); sxy = sum(x * y for x, y in zip(xs, ys))
    slope = (n * sxy - sx * sy) / (n * sxx - sx * sx)
    intercept = (sy - slope * sx) / n
    mean = sy / n
    ss_res = sum((y - (slope * x + intercept)) ** 2 for x, y in zip(xs, ys))
    ss_tot = sum((y - mean) ** 2 for y in ys)
    r2 = 1 - ss_res / ss_tot if ss_tot > 0 else 0.0
    return slope, intercept, r2


def _spin_until(target_dist, ref_count):
    t0 = time.perf_counter()
    while abs((avg_count() - ref_count) * M_PER_PULSE) < target_dist:
        if time.perf_counter() - t0 > MAX_SEG_S:
            return False
        time.sleep(0.003)
    return True


def main():
    print("=" * 58)
    print(" KALIBRASI FF RAMP-DOWN (kinetik, %d titik)" % len(THROTTLES_DOWN))
    print("=" * 58)
    setup_gpio()
    hw_reset()
    time.sleep(0.3)
    try:
        kit = MotorKit(i2c=board.I2C(), address=PCA_ADDR)
        mR, mL = kit.motor2, kit.motor1
        print("[motor] OK @0x%02x — motor2=KANAN, motor1=KIRI" % PCA_ADDR)
    except Exception as e:
        print("[motor] GAGAL: %s" % e)
        return

    v_cal = None
    if HAS_INA:
        try:
            ina = INA219(board.I2C(), addr=INA219_ADDR)
            v_cal = float(ina.bus_voltage)
            print("[ina219] V_cal = %.2f V" % v_cal)
        except Exception as e:
            print("[ina219] gagal: %s" % e)
    if v_cal is None:
        try:
            v_cal = float(input("INA tak terbaca. Tegangan baterai (V): "))
        except Exception:
            v_cal = 12.1

    print("\nRuang ~1.3 m di DEPAN. Robot maju ~0.9m (sambil throttle turun) lalu balik.")
    try:
        input("Enter untuk MULAI...")
    except Exception:
        pass

    thr_ok, vR_list, vL_list = [], [], []
    c_origin = avg_count()
    try:
        first = True
        for thr in THROTTLES_DOWN:
            mR.throttle = thr
            mL.throttle = thr
            if first:
                time.sleep(KICK_S)   # KICKSTART awal (patahkan gesekan statis)
                first = False
            # penyesuaian (jangan stop — roda tetap bergerak = kinetik)
            c_s = avg_count()
            if not _spin_until(SETTLE_DIST, c_s):
                print("  throttle=%.2f -> STALL (roda berhenti, di bawah kinetik)" % thr)
                continue
            # ukur
            cmR, cmL = _cnt_R, _cnt_L
            cm = (cmR + cmL) / 2.0
            tm = time.perf_counter()
            ok = _spin_until(MEASURE_DIST, cm)
            ceR, ceL = _cnt_R, _cnt_L
            te = time.perf_counter()
            dt = te - tm
            if not ok or dt <= 0:
                print("  throttle=%.2f -> STALL saat ukur" % thr)
                continue
            vR = abs(ceR - cmR) * M_PER_PULSE / dt
            vL = abs(ceL - cmL) * M_PER_PULSE / dt
            print("  throttle=%.2f -> v_R=%.3f  v_L=%.3f m/s" % (thr, vR, vL))
            thr_ok.append(thr); vR_list.append(vR); vL_list.append(vL)
    except KeyboardInterrupt:
        print("\ndibatalkan.")
    finally:
        # stop + balik ke tempat
        mR.throttle = 0.0
        mL.throttle = 0.0
        time.sleep(0.3)
        fwd = (avg_count() - c_origin) * M_PER_PULSE
        if abs(fwd) > 0.05:
            cb = avg_count()
            mR.throttle = -THROTTLES_DOWN[0]
            mL.throttle = -THROTTLES_DOWN[0]
            _spin_until(abs(fwd), cb)
        mR.throttle = 0.0
        mL.throttle = 0.0
        hw_reset()
        try:
            GPIO.cleanup()
        except Exception:
            pass

    if len(thr_ok) < 2:
        print("Titik valid tak cukup (roda stall terlalu cepat).")
        return

    slopeR, interR, r2R = linfit(vR_list, thr_ok)
    slopeL, interL, r2L = linfit(vL_list, thr_ok)

    out = []
    out.append("=" * 58)
    out.append(" HASIL KALIBRASI FF RAMP-DOWN")
    out.append("=" * 58)
    out.append("KANAN: throttle = %.4f + %.4f * v   (R^2=%.3f)" % (interR, slopeR, r2R))
    out.append("KIRI : throttle = %.4f + %.4f * v   (R^2=%.3f)" % (interL, slopeL, r2L))
    out.append("")
    out.append(">>> TEMPEL ke bismillah/config.py:")
    out.append("FF_INTERCEPT_R, FF_SLOPE_R = %.4f, %.4f" % (interR, slopeR))
    out.append("FF_INTERCEPT_L, FF_SLOPE_L = %.4f, %.4f" % (interL, slopeL))
    out.append("V_REF_COMP       = %.2f   # = V_cal" % v_cal)
    out.append("USE_BATTERY_COMP = True")
    out.append("")
    out.append("Data mentah (throttle, v_R, v_L):")
    for t_, r_, l_ in zip(thr_ok, vR_list, vL_list):
        out.append("  %.2f  %.3f  %.3f" % (t_, r_, l_))
    txt = "\n".join(out)
    print("\n" + txt)
    try:
        import os
        os.makedirs(os.path.dirname(SAVE_PATH), exist_ok=True)
        with open(SAVE_PATH, "w") as f:
            f.write(txt + "\n")
        print("\n[saved] %s" % SAVE_PATH)
    except Exception as e:
        print("[save gagal] %s" % e)

    # cek intercept masuk akal (harus mendekati ambang kinetik, BUKAN ~0.03)
    if interR < 0.06 or interL < 0.06:
        print("\n!! Intercept masih rendah (<0.06) — titik terendah mungkin masih terlalu cepat.")
        print("   Coba turunkan THROTTLES_DOWN (mis. tambah 0.25, 0.24) sampai mendekati stall.")
    else:
        print("\nIntercept tampak sehat. Bandingkan dgn FF lama (R~0.15, L~0.09).")
    print("Setelah tempel: build ulang, UJI, dan bandingkan dgn run bagusmu. Simpan FF lama sbg cadangan.")


if __name__ == "__main__":
    main()
