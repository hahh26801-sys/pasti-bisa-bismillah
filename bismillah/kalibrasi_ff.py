#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
kalibrasi_ff.py — KALIBRASI FEED-FORWARD MULTI-TITIK (standalone, BUKAN node ROS 2).

★ PERBAIKAN ANTI-NABRAK ★
Versi lama maju berbasis WAKTU -> di throttle tinggi bisa 2 m sekali maju -> nabrak dinding.
Versi ini berbasis JARAK: maju paling jauh ~ (SETTLE_DIST+MEASURE_DIST) lalu MUNDUR menutup
jarak yg sama (closed-loop pakai encoder). Robot tetap di area ~0.5 m, berapa pun throttle.

Throttle uji HARUS di atas dead zone (kiri ~0.32) supaya kedua roda berputar.

Cara jalan (baterai PENUH, robot di lantai, ruang ~1 m di DEPAN):
    python3 kalibrasi_ff.py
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

# Titik kalibrasi — SEMUA di atas dead zone (kiri ~0.32). Rentang rendah = dekat operasi.
THROTTLES    = [0.32, 0.36, 0.40, 0.44, 0.48]
SETTLE_DIST  = 0.12    # m — jarak "pemanasan" yg dibuang sebelum ukur
MEASURE_DIST = 0.30    # m — jarak diukur (kecepatan = jarak / waktu)
PAUSE_S      = 0.8     # jeda antar titik
MAX_LEG_S    = 4.0     # batas waktu satu leg (safety, kalau roda tak gerak)
SAVE_PATH    = "/ta_jetbot_ws/bismillah/kalibrasi_ff_hasil.txt"
# ╚════════════════════════════════════════════════════════════════╝

# ── import board DULU (perbaikan konflik mode GPIO) ──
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


def get_counts():
    return _cnt_R, _cnt_L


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


def _drive_until(mR, mL, thr, dist_target, ref_count):
    """Putar motor di throttle `thr` sampai |avg_count-ref| * M_PER_PULSE >= dist_target."""
    mR.throttle = thr
    mL.throttle = thr
    t0 = time.perf_counter()
    while abs((avg_count() - ref_count) * M_PER_PULSE) < dist_target:
        if time.perf_counter() - t0 > MAX_LEG_S:
            break
        time.sleep(0.003)


def measure_one(mR, mL, thr):
    """Maju (settle+ukur, berbasis jarak), lalu mundur menutup jarak. Kembalikan (vR, vL, fwd_m)."""
    c0 = avg_count()
    # leg maju: lewati jarak settle (motor terus jalan, jangan stop)
    _drive_until(mR, mL, thr, SETTLE_DIST, c0)
    # mulai ukur
    cmR, cmL = get_counts()
    cm = (cmR + cmL) / 2.0
    tm = time.perf_counter()
    _drive_until(mR, mL, thr, SETTLE_DIST + MEASURE_DIST, c0)
    ceR, ceL = get_counts()
    te = time.perf_counter()
    mR.throttle = 0.0
    mL.throttle = 0.0
    dt = te - tm
    vR = abs(ceR - cmR) * M_PER_PULSE / dt if dt > 0 else 0.0
    vL = abs(ceL - cmL) * M_PER_PULSE / dt if dt > 0 else 0.0
    fwd = ((ceR + ceL) / 2.0 - c0) * M_PER_PULSE
    time.sleep(0.3)
    # leg mundur: tutup jarak maju (closed-loop)
    cb0 = avg_count()
    _drive_until(mR, mL, -thr, abs(fwd), cb0)
    mR.throttle = 0.0
    mL.throttle = 0.0
    time.sleep(PAUSE_S)
    return vR, vL, fwd


def main():
    print("=" * 56)
    print(" KALIBRASI FEED-FORWARD MULTI-TITIK (%d titik, anti-nabrak)" % len(THROTTLES))
    print("=" * 56)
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
            print("[ina219] V_cal terdeteksi = %.2f V" % v_cal)
        except Exception as e:
            print("[ina219] gagal: %s" % e)
    if v_cal is None:
        try:
            v_cal = float(input("INA tak terbaca. Masukkan tegangan baterai (V): "))
        except Exception:
            v_cal = 12.1

    print("\nLetakkan robot di lantai, ruang ~1 m di DEPAN (robot maju ~0.4m lalu mundur balik).")
    print("Pakai SAAT BATERAI PENUH. Lantai harus tidak licin (hindari selip).")
    try:
        input("Enter untuk MULAI sapuan...")
    except Exception:
        pass

    thr_ok, vR_list, vL_list = [], [], []
    try:
        for thr in THROTTLES:
            vR, vL, fwd = measure_one(mR, mL, thr)
            tag = ""
            if vR < 0.02 or vL < 0.02:
                tag = "  <-- roda nyaris diam (di bawah dead zone? naikkan throttle)"
            print("  throttle=%.2f -> v_R=%.3f  v_L=%.3f m/s   (maju %.2fm)%s" % (thr, vR, vL, fwd, tag))
            thr_ok.append(thr); vR_list.append(vR); vL_list.append(vL)
    except KeyboardInterrupt:
        print("\ndibatalkan.")
    finally:
        mR.throttle = 0.0
        mL.throttle = 0.0
        hw_reset()
        try:
            GPIO.cleanup()
        except Exception:
            pass

    if len(thr_ok) < 2:
        print("Titik tak cukup.")
        return

    # cek monotonik (deteksi nabrak/selip)
    def non_monotonic(v):
        return any(v[i + 1] < v[i] - 0.03 for i in range(len(v) - 1))
    warn_mono = non_monotonic(vR_list) or non_monotonic(vL_list)

    slopeR, interR, r2R = linfit(vR_list, thr_ok)
    slopeL, interL, r2L = linfit(vL_list, thr_ok)

    out = []
    out.append("=" * 56)
    out.append(" HASIL KALIBRASI FF")
    out.append("=" * 56)
    out.append("KANAN: throttle = %.4f + %.4f * v    (R^2=%.3f)" % (interR, slopeR, r2R))
    out.append("KIRI : throttle = %.4f + %.4f * v    (R^2=%.3f)" % (interL, slopeL, r2L))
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

    if warn_mono:
        print("\n!! PERINGATAN: kecepatan TIDAK monoton (turun saat throttle naik).")
        print("   Hampir pasti robot NABRAK / roda SELIP. JANGAN pakai hasil ini — ulangi dgn ruang lebih.")
    elif r2R < 0.9 or r2L < 0.9:
        print("\n!! R^2 < 0.9 — data berisik. Periksa selip / ulangi.")
    else:
        print("\nOK — data mulus. Aman ditempel ke config.py.")


if __name__ == "__main__":
    main()
