# PANDUAN — Kalibrasi Feed-Forward Multi-Titik + Kompensasi Baterai

Tujuan: bikin FF akurat di **rentang operasi** + dapat `V_cal` supaya **kompensasi baterai**
bekerja benar → jalur konsisten di level baterai mana pun.

**Lakukan SEKALI, SAAT BATERAI PENUH.** (Supaya `V_cal` = tegangan penuh, lalu comp benar.)

---

## Langkah 1 — Jalankan kalibrasi (standalone, TANPA ROS 2)

Skrip `kalibrasi_ff.py` berdiri sendiri (tak perlu `colcon`). Dari dalam container:

```bash
python3 /ta_jetbot_ws/src/bismillah/kalibrasi_ff.py
```

- Letakkan robot di **lantai**, sediakan ruang **~1.5 m** (robot maju lalu mundur tiap titik).
- Skrip akan: baca tegangan INA (= `V_cal`), lalu menyapu 7 throttle (0.28→0.55), mengukur
  kecepatan tiap roda, dan **fit garis** throttle↔kecepatan per roda.
- **Penting**: roda harus di lantai (beban realistis) — JANGAN diangkat (beban beda → FF salah).

Contoh keluaran:
```
  throttle=0.28 -> v_R=0.235  v_L=0.221 m/s
  ...
KANAN: throttle = 0.1601 + 0.5210 * v    (R^2=0.992)
KIRI : throttle = 0.1003 + 0.5944 * v    (R^2=0.989)

>>> TEMPEL 5 baris ini ke bismillah/config.py:
FF_INTERCEPT_R, FF_SLOPE_R = 0.1601, 0.5210
FF_INTERCEPT_L, FF_SLOPE_L = 0.1003, 0.5944
V_REF_COMP       = 12.10   # = V_cal
USE_BATTERY_COMP = True
```
Hasil juga tersimpan di `/ta_jetbot_ws/bismillah/kalibrasi_ff_hasil.txt`.

> **Cek R²**: kalau R² ≥ 0.95 → garis bagus. Kalau < 0.9 → data berisik (roda selip / ruang
> kurang) → ulangi. Kalau ada baris "roda nyaris diam", berarti throttle terendah di bawah
> dead zone — naikkan throttle terkecil di `THROTTLES` (mis. mulai 0.30).

---

## Langkah 2 — Tempel hasil ke `config.py`

Buka `bismillah/config.py`, ganti 4 angka FF + set 2 baris comp dengan keluaran skrip:

```python
FF_INTERCEPT_R, FF_SLOPE_R = 0.1601, 0.5210   # dari kalibrasi
FF_INTERCEPT_L, FF_SLOPE_L = 0.1003, 0.5944   # dari kalibrasi
...
USE_BATTERY_COMP = True     # nyalakan comp
V_REF_COMP       = 12.10    # = V_cal (tegangan saat kalibrasi)
```

---

## Langkah 3 — Build ulang & jalankan

```bash
cd /ta_jetbot_ws
colcon build --packages-select bismillah
source install/setup.bash
ros2 run bismillah master_node
```

Di banner akan terlihat `batt_comp=True`. Saat baterai turun, throttle otomatis dinaikkan
(`× V_cal/V_sekarang`). Kalau baterai sangat rendah, muncul peringatan `BATERAI RENDAH`.

---

## Langkah 4 — Setel ulang gain (kemungkinan perlu)

FF berubah → perilaku inner-loop sedikit berubah → **kemungkinan perlu setel ulang gain
KBBC sedikit** (lihat `panduan_tuning_kbbc.md`). Mulai dari gain sekarang
(Kx=0.8, Ky=10, Kth=2.5, Kd=1.0), sesuaikan kalau jalur berubah.

---

## Yang perlu diingat

- **Comp menambal VARIASI BATERAI**, bukan caster. Selisih nyata ~5–8cm (selip/caster) tetap.
- `V_REF_COMP` HARUS = `V_cal` (tegangan saat kalibrasi). Kalau kamu kalibrasi di baterai
  penuh, `V_cal` = tegangan penuh ✓.
- Kalibrasi ulang hanya kalau ganti motor/roda — **bukan** tiap run, **bukan** saat baterai turun.
- Mau ubah titik kalibrasi? Edit `THROTTLES` di atas `kalibrasi_ff.py` (mis. tambah titik /
  ubah rentang). Lebih banyak titik di rentang operasi = lebih akurat.
