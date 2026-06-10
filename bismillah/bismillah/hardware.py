# -*- coding: utf-8 -*-
"""
hardware.py — lapisan hardware (di-port dari pid_lurusv5.py + diamond_kbbc_v10.py).

★ PERBAIKAN KONFLIK MODE GPIO ★
Gejala lama: "[motor] GAGAL init (A different mode has already been set!)".
Sebab: `import board` (Adafruit Blinka — dipakai MotorKit/INA219) saat di-import
memanggil GPIO.setmode(TEGRA_SOC). Kalau encoder sudah setmode(BOARD) DULUAN -> konflik.
Solusi (meniru pid_lurusv5.py yang JALAN):
  1) import board DI ATAS (sebelum GPIO encoder),
  2) Encoders: GPIO.cleanup() + setwarnings(False) SEBELUM setmode(BOARD),
  3) Motors: _hw_reset() (reset PCA via smbus) sebelum MotorKit.

  * Encoders : encoder 1-kanal 20 PPR, kecepatan = HITUNG-PULSA dalam jendela WINDOW_S.
  * Motors   : MotorKit @0x60 -> motor2=KANAN, motor1=KIRI.
  * PowerMonitor : INA219 @0x41; startup baca tegangan sekali sbg V_BATT_NOMINAL (auto).
"""
import math
import time
import collections
from . import config as C

RAD_PER_PULSE = 2.0 * math.pi / C.PPR

# ── Import Blinka/board DI ATAS (KRUSIAL: sebelum GPIO encoder) ──
try:
    import board
    from adafruit_motorkit import MotorKit
    _HAS_MOTOR = True
    _MOTOR_ERR = None
except Exception as _e:
    _HAS_MOTOR = False
    _MOTOR_ERR = _e

try:
    from adafruit_ina219 import INA219
    _HAS_INA = True
except Exception:
    _HAS_INA = False


def _hw_reset():
    """Reset register PCA9685 via SMBus (spt pid_lurusv5) — motor init bersih."""
    try:
        import smbus
        bus = smbus.SMBus(1)
        for ch in range(16):
            base = 0x06 + ch * 4
            for r in range(4):
                bus.write_byte_data(C.PCA_ADDR, base + r, 0x00)
        bus.close()
    except Exception:
        pass
    time.sleep(0.15)


# ───────────────────────── ENCODERS ─────────────────────────
class Encoders:
    def __init__(self):
        self._cnt_R = 0
        self._cnt_L = 0
        self._t_R = collections.deque()
        self._t_L = collections.deque()
        self._gpio = None
        self._setup_gpio()

    def _setup_gpio(self):
        try:
            import Jetson.GPIO as GPIO
            self._gpio = GPIO
            GPIO.setwarnings(False)
            # ← bersihkan mode yg mungkin di-set Blinka (TEGRA_SOC) saat import board
            try:
                GPIO.cleanup()
            except Exception:
                pass
            time.sleep(0.1)
            GPIO.setmode(GPIO.BOARD)
            GPIO.setup(C.PIN_KANAN, GPIO.IN)
            GPIO.setup(C.PIN_KIRI, GPIO.IN)
            GPIO.add_event_detect(C.PIN_KANAN, GPIO.FALLING, callback=self._cb_R, bouncetime=2)
            GPIO.add_event_detect(C.PIN_KIRI, GPIO.FALLING, callback=self._cb_L, bouncetime=2)
            print("[gpio] OK  KANAN=PIN%d  KIRI=PIN%d" % (C.PIN_KANAN, C.PIN_KIRI))
        except Exception as e:
            print("[gpio] GAGAL setup (%s) — encoder tak akan menghitung!" % e)

    def _cb_R(self, ch):
        self._cnt_R += 1
        self._t_R.append(time.time())

    def _cb_L(self, ch):
        self._cnt_L += 1
        self._t_L.append(time.time())

    def reset(self):
        self._cnt_R = 0
        self._cnt_L = 0
        self._t_R.clear()
        self._t_L.clear()

    def get_counts(self):
        return self._cnt_R, self._cnt_L

    def _omega(self, dq, now):
        while dq and (now - dq[0]) > C.WINDOW_S:
            dq.popleft()
        n = len(dq)
        return n * RAD_PER_PULSE / C.WINDOW_S

    def get_omega(self, now=None):
        if now is None:
            now = time.time()
        return self._omega(self._t_R, now), self._omega(self._t_L, now)

    def cleanup(self):
        if self._gpio is not None:
            try:
                self._gpio.cleanup()
            except Exception:
                pass


# ───────────────────────── MOTORS ─────────────────────────
class Motors:
    def __init__(self):
        self.mR = None
        self.mL = None
        self._init()

    def _init(self):
        if not _HAS_MOTOR:
            print("[motor] library tak ada (%s)" % _MOTOR_ERR)
            return
        try:
            _hw_reset()
            time.sleep(0.3)
            kit = MotorKit(i2c=board.I2C(), address=C.PCA_ADDR)
            self.mR = kit.motor2   # KANAN
            self.mL = kit.motor1   # KIRI
            print("[motor] OK @0x%02x — motor2=KANAN, motor1=KIRI" % C.PCA_ADDR)
        except Exception as e:
            print("[motor] GAGAL init (%s)" % e)

    @staticmethod
    def _clamp(x):
        return max(-1.0, min(1.0, x))

    def set(self, tR, tL):
        if self.mR is not None:
            try:
                self.mR.throttle = self._clamp(tR)
            except Exception:
                pass
        if self.mL is not None:
            try:
                self.mL.throttle = self._clamp(tL)
            except Exception:
                pass

    def stop(self):
        self.set(0.0, 0.0)


# ───────────────────────── POWER (INA219) ─────────────────────────
class PowerMonitor:
    """Baca INA219. Startup: tegangan awal dipakai sbg V_BATT_NOMINAL (auto-detect)."""
    def __init__(self):
        self.v_nominal = C.V_BATT_NOMINAL_FALLBACK
        self.ok = False
        self._dev = None
        if not C.USE_INA219:
            print("[ina219] OFF — pakai fallback %.2fV" % self.v_nominal)
            return
        if not _HAS_INA:
            print("[ina219] library tak terpasang — pakai fallback %.2fV "
                  "(pip install adafruit-circuitpython-ina219)" % self.v_nominal)
            return
        try:
            self._dev = INA219(board.I2C(), addr=C.INA219_ADDR)
            v0 = float(self._dev.bus_voltage)
            if 5.0 < v0 < 15.0:
                self.v_nominal = v0
            self.ok = True
            print("[ina219] OK @0x%02x — V_nominal terdeteksi = %.2fV" % (C.INA219_ADDR, self.v_nominal))
        except Exception as e:
            print("[ina219] tak terbaca (%s) — pakai fallback %.2fV" % (e, self.v_nominal))

    def read(self):
        if not self.ok:
            return self.v_nominal, 0.0
        try:
            v = float(self._dev.bus_voltage)
            i = float(self._dev.current) / 1000.0
            return v, i
        except Exception:
            return self.v_nominal, 0.0
