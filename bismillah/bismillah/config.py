# -*- coding: utf-8 -*-
"""
config.py — SEMUA PARAMETER DI-HARDCODE DI SINI (edit di file ini, BUKAN command).
Port dari diamond_kbbc_v10.py (Option B sinkron + Option A pursuit) ke ROS 2 Humble.
Nilai diambil dari kalibrasi_fisik.json + pid_lurusv5.py + setelan terbaikmu.
"""
import math

# ════════ MODE & FLAG (ubah sesuka hati di sini) ════════
START_ON_PATH   = False   # True = Option B (mulai sinkron di sudut 1)
                          # False = Option A (mulai di pusat, PURSUIT ke rabbit) — spt Fig 6
N_PUTARAN       = 1.0     # jumlah putaran diamond

USE_SPEED_CAP   = True    # cap kecepatan roda <= V_CAP (idemu)
USE_AIM_OFF     = False   # over-turn ke dalam di sisi 3->4 & 4->1 (lawan drift caster)
USE_TURN_BOOST  = False   # dorong roda luar saat belok (biasanya nihil — biarkan OFF)
# Inner-loop: JANGAN nyalakan (merusak kehalusan) — biarkan semua OFF:
USE_PERIOD_OMEGA = False
USE_KICKSTART    = False
USE_GENTLE_CORNER= False

# ════════ GAIN KBBC (outer loop) — bisa kamu ubah sesuka hati ════════
KX        = 0.8
KY        = 10.0
KTH       = 2.5
K_DIRECT  = 1.0

# ════════ TRAYEKTORI DIAMOND ════════
K_DIAMOND   = 0.8         # setengah-diagonal (m)
V_EDGE_MAX  = 0.25        # kecepatan referensi maksimum (m/s) — sesuai maumu

# ════════ PURSUIT (Option A) ════════
PURSUIT_THRESH = 0.12     # m — jarak ke rabbit < ini -> "tertangkap" -> tracking posture

# ════════ AIM-OFF per sisi (derajat) [1->2, 2->3, 3->4, 4->1] ════════
AIM_OFF_DEG = [0.0, 0.0, 8.0, 8.0]

# ════════ SPEED CAP & SUDUT ════════
V_CAP            = 0.25   # m/s — cap kecepatan roda (lurus & belok)
ARC_PIVOT_ENABLE = True
ARC_PIVOT_ETH_DEG= 25.0
TURN_BOOST_MAX   = 0.08
TURN_BOOST_ETH_DEG = 25.0

# ════════ SATURASI COMMAND ════════
V_CMD_MIN, V_CMD_MAX = -0.30, 0.30
W_CMD_MIN, W_CMD_MAX = -2.50, 2.50

# ════════ HARDWARE / KALIBRASI FISIK (dari kalibrasi_fisik.json) ════════
PIN_KANAN = 12           # encoder kanan (BOARD)
PIN_KIRI  = 36           # encoder kiri  (BOARD)
PCA_ADDR  = 0x60         # MotorKit;  motor2=KANAN, motor1=KIRI
PPR        = 20
R_WHEEL    = 0.0328                          # radius efektif (kalibrasi manual)
M_PER_PULSE= 2 * math.pi * R_WHEEL / PPR     # = 0.010309 m/pulsa
WHEELBASE_W= 0.115       # FIX-CAL: tes rotasi 35 pulsa -> 0.115 (json 0.13 BELUM dikalibrasi)
DEAD_R, DEAD_L = 0.26, 0.30                  # dead zone (kalibrasi)

# ════════ FEED-FORWARD (garis: throttle = intercept + slope * v_roda[m/s]) ════════
# Default di bawah = FF 2-titik lamamu PERSIS (0.25->0.288/0.245 ; 0.833->0.60).
# Setelah kalibrasi multi-titik (kalibrasi_ff.py), GANTI 4 angka ini dgn hasilnya.
FF_INTERCEPT_R, FF_SLOPE_R = 0.1542, 0.5352
FF_INTERCEPT_L, FF_SLOPE_L = 0.0928, 0.6089

# ════════ INNER PID (kecepatan roda) ════════
KP, KI, KD = 0.03, 0.05, 0.0
I_MAX      = 2.0
LOOP_HZ    = 100
DT         = 1.0 / LOOP_HZ
WINDOW_S   = 0.040       # jendela hitung-pulsa (metode v5 — HALUS)
LPF_A      = 0.4

# ════════ DAYA / INA219 ════════
USE_INA219      = True
INA219_ADDR     = 0x41
# V_BATT_NOMINAL akan DIISI OTOMATIS oleh INA219 saat startup (lihat hardware.py).
# Nilai di bawah hanya fallback bila INA219 tak terbaca:
V_BATT_NOMINAL_FALLBACK = 11.3

# ════════ KOMPENSASI BATERAI (default OFF — baca PANDUAN soal V_cal) ════════
# throttle dikali (V_REF / V_sekarang) agar kecepatan konsisten lintas-baterai.
# PENTING: V_REF idealnya = TEGANGAN SAAT FF DIKALIBRASI (bukan tegangan penuh!).
# Karena V_cal-mu tak tercatat, biarkan OFF dulu (port meniru v10 persis).
# Kalau mau pakai: kalibrasi FF di tegangan yg dicatat, set V_REF=tegangan itu, lalu True.
USE_BATTERY_COMP = False
V_REF_COMP       = 12.1   # placeholder (tegangan penuhmu) — ganti dgn V_cal nyata bila comp ON

# ════════ LOG ════════
LOG_DIR = "/ta_jetbot_ws/bismillah"   # tempat simpan CSV

# ════════ KONSTANTA LOOP (dari diamond_kbbc_v10.py — JANGAN diubah tanpa alasan) ════════
L_HALF       = WHEELBASE_W / 2.0
A_LIN_MAX    = 0.8       # rate limiter percepatan linear (m/s^2)
A_ANG_MAX    = 2.0       # rate limiter percepatan angular (rad/s^2)
K_SYNC       = 0.0       # cross-coupling sinkron roda (OFF — biarkan 0)
SYNC_ETH_DEG = 20.0
ARC_PIVOT_ETH_DEG_ = ARC_PIVOT_ETH_DEG   # alias
V_INNER_MIN  = 0.04      # roda-dalam minimal saat belok (hanya jika gentle-corner ON)
OM_STALL     = 1.0       # rad/s — di bawah ini dianggap diam (untuk kickstart)
KICK_MARGIN  = 0.03

# ════════ STARTUP ════════
START_DELAY_S = 3.0      # hitung mundur (detik) sebelum mulai (taruh robot dulu)
PRINT_EVERY   = 50       # cetak progres tiap N loop
PUBLISH_STATE = True     # publish /jetbot/state (untuk LabVIEW/monitoring nanti)

# ════════ PERINGATAN BATERAI RENDAH ════════
LOW_BATT_WARN_V = 9.8    # kalau INA baca < ini saat start -> peringatan (comp mendekati mentok)
