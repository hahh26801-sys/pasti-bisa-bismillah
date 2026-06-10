# PANDUAN — Paket ROS 2 "bismillah" (KBBC Diamond JetBot)

Port dari `diamond_kbbc_v10.py` ke **ROS 2 Humble** (Jetson Nano, Python 3.6).
Arsitektur: **MASTER NODE + MODUL** (semua dalam satu node = latensi rendah, meniru
`master_node` simulasi). Perilaku kontrol **identik v10** — gain & FF & kalibrasi sama.

---

## 1. Struktur paket

```
bismillah/
├── package.xml            # manifest ROS 2 (ament_python)
├── setup.py               # entry point: master_node
├── setup.cfg
├── resource/bismillah
├── launch/
│   └── diamond.launch.py  # ros2 launch
└── bismillah/
    ├── config.py          # ★ SEMUA PARAMETER DI SINI (edit di file ini)
    ├── hardware.py        # encoder (GPIO) + motor (MotorKit) + INA219
    ├── trajectory.py      # belah-ketupat (Eq.40)
    ├── kbbc.py            # KBBC + K_direct + inverse-kin + feed-forward
    ├── inner_loop.py      # loop dalam kecepatan roda (FF + PID) — JANGAN diubah
    └── master_node.py     # node: timer 100 Hz = satu iterasi loop diamond
```

---

## 2. Menaruh paket + build

ROS 2 (colcon) **membangun paket dari `<workspace>/src/`**. Foldermu sekarang
`/ta_jetbot_ws/bismillah` belum di dalam `src/`. Rekomendasi:

```bash
# Workspace = /ta_jetbot_ws ; taruh paket di src/
mkdir -p /ta_jetbot_ws/src
cp -r bismillah /ta_jetbot_ws/src/        # hasil ekstrak -> /ta_jetbot_ws/src/bismillah/

cd /ta_jetbot_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select bismillah
source install/setup.bash
```

> Kalau colcon tak ketemu paket: pastikan strukturnya `/ta_jetbot_ws/src/bismillah/package.xml`.

---

## 3. Menjalankan

**Letakkan robot dulu** sesuai mode (lihat di bawah), lalu:

```bash
# cara 1
ros2 run bismillah master_node

# cara 2 (lewat launch)
ros2 launch bismillah diamond.launch.py
```

Saat start ada **hitung mundur `START_DELAY_S` detik** (default 3 dtk — pengganti
tombol Enter yang dulu, karena `input()` memblokir di ROS 2). Setelah selesai,
log CSV otomatis tersimpan di `LOG_DIR` (default `/ta_jetbot_ws/bismillah`) bernama
`log_optionA_YYYYMMDD_HHMMSS.csv` (format 25 kolom **sama** dengan v9/v10).

Hentikan paksa: `Ctrl+C` (motor otomatis di-stop + GPIO dibersihkan).

**Posisi awal robot:**
- **Option A** (`START_ON_PATH=False`, default): taruh di **PUSAT (0,0) menghadap +x (timur)**. Robot mengejar rabbit lalu menjejak (spt Fig 6).
- **Option B** (`START_ON_PATH=True`): taruh di **sudut 1 (kanan) menghadap sudut 2 (heading 135°)**. Langsung sinkron.

---

## 4. Mengubah parameter — semua di `bismillah/config.py`

Edit file, lalu **build ulang** (`colcon build --packages-select bismillah`) atau
gunakan `--symlink-install` sekali agar edit langsung berlaku tanpa build ulang:
```bash
colcon build --packages-select bismillah --symlink-install
```

### Yang AMAN & sering diubah
| Parameter | Arti | Nilai sekarang |
|---|---|---|
| `START_ON_PATH` | False=Option A (pursuit), True=Option B (sinkron) | `False` |
| `N_PUTARAN` | jumlah putaran diamond | `1.0` |
| `KX` | gain longitudinal (maju) | `0.8` |
| `KY` | gain lateral (cross-track) | `10.0` |
| `KTH` | gain heading sepanjang lintasan | `2.5` |
| `K_DIRECT` | gain belok di sudut (tak diskala vr) | `1.0` |
| `K_DIAMOND` | setengah-diagonal diamond (m) | `0.8` |
| `V_EDGE_MAX` | kecepatan referensi maks (m/s) | `0.25` |
| `USE_SPEED_CAP` / `V_CAP` | batasi kecepatan roda ≤ V_CAP | `True` / `0.25` |
| `USE_AIM_OFF` / `AIM_OFF_DEG` | over-turn ke dalam sisi 3→4 & 4→1 (lawan drift) | `False` / `[0,0,8,8]` |
| `PURSUIT_THRESH` | jarak "rabbit tertangkap" (m) | `0.12` |
| `START_DELAY_S` | hitung mundur sebelum jalan | `3.0` |
| `LOG_DIR` | folder simpan CSV | `/ta_jetbot_ws/bismillah` |

> Panduan menyetel gain detail (gejala → aksi) ada di `panduan_tuning_kbbc.md` (file terpisah).

### JANGAN diubah tanpa alasan kuat (inner loop = sumber KEHALUSAN)
`KP, KI, KD, LPF_A, WINDOW_S` dan FF (`FF_INTERCEPT_R/L, FF_SLOPE_R/L` — kecuali sehabis kalibrasi multi-titik).
Mengutak-atik ini bisa membuat gerak **patah-patah/menyentak** (pelajaran dari v1–v6).
Begitu juga flag `USE_PERIOD_OMEGA / USE_KICKSTART / USE_GENTLE_CORNER` — **biarkan OFF**.

### Kalibrasi fisik (biasanya tetap)
`DEAD_R/L, R_WHEEL, M_PER_PULSE, WHEELBASE_W, PIN_KANAN/KIRI, PCA_ADDR, PPR` —
dari `kalibrasi_fisik.json`-mu. `WHEELBASE_W=0.115` (tes rotasi, bukan 0.13 json).

---

## 5. Catatan penting

### (a) Library INA219
Dockerfile-mu memasang `adafruit-circuitpython-motorkit` tetapi **TIDAK** memasang
library INA219. Untuk auto-deteksi tegangan baterai, pasang:
```bash
python3 -m pip install adafruit-circuitpython-ina219
```
Kalau tak terpasang/tak terbaca → otomatis **fallback** ke `V_BATT_NOMINAL_FALLBACK`
(11.3V) dan tetap jalan. INA219 hanya untuk LOG tegangan + (opsi) kompensasi baterai —
**tidak** memengaruhi kontrol bila comp OFF.

### (b) Kompensasi baterai & "tegangan penuh 12.1V" — PENTING
Kompensasi baterai **default OFF** (`USE_BATTERY_COMP=False`) agar port ini meniru v10
**persis**. Kalau nanti ingin menyalakannya, ada nuansa:

> `V_REF_COMP` **harus = tegangan saat FF-mu DIKALIBRASI**, **BUKAN** tegangan penuh.
> 12.1V (penuh) **bukan** tegangan kalibrasi FF-mu. FF-mu (titik 0.288/0.245 & 0.60)
> diukur dari CSV di level baterai yang **tak tercatat**. Kalau comp dinyalakan dengan
> `V_REF_COMP=12.1`, robot akan **salah kompensasi** (mendorong terlalu kuat saat
> baterai di bawah 12.1).

**Cara benar pakai comp:** jalankan `kalibrasi_ff.py` di baterai penuh (lihat
**PANDUAN_KALIBRASI_FF.md**) → dapat FF + `V_cal`, tempel ke config, set `USE_BATTERY_COMP=True`.

### (c) Setel ulang gain setelah port
Timing ROS 2 (timer 100 Hz) sedikit beda dari loop `while+sleep` di v10. Gain
Kx=0.8/Ky=10/Kth=2.5/Kd=1.0 adalah titik awal yang baik, tapi **bersiap menyetel ulang**
sedikit setelah lihat hasil nyata.

### (d) Batas bawah error
Seperti v9/v10: error nyata ~10–15cm yang bervariasi per baterai itu **wajar** untuk
diff-drive + caster pasif + encoder kuantisasi. Odometry drift ~3–4cm; selisih ke nyata
= selip/caster yang tak terlihat odometry. Port ini **tidak** mengubah batas itu.
