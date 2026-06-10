# -*- coding: utf-8 -*-
"""
master_node.py — MASTER NODE (rclpy). Menyatukan semua modul dalam SATU node
(latensi rendah, meniru master_node simulasi). Timer 100 Hz = SATU iterasi loop
diamond v10: odometry -> reference (+pursuit Option A) -> KBBC -> rate/sat ->
arc-pivot -> inverse-kin (+speed cap) -> inner-loop (FF+PID) -> tulis motor ->
log CSV + publish /jetbot/state.

Jalankan:  ros2 run bismillah master_node      (atau lewat launch)
Parameter: SEMUA di bismillah/config.py (edit di sana).
"""
import os
import csv
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from . import config as C
from .hardware import Encoders, Motors, PowerMonitor
from .trajectory import DiamondTrajectory
from .kbbc import KBBC, inverse_kinematics
from .inner_loop import InnerLoop


CSV_HEADER = [
    "Time", "X_true", "Y_true", "Theta_true", "X_est", "Y_est", "Theta_est",
    "V_rob", "W_rob", "Ex", "Ey", "Eth", "Vr", "Wr",
    "Volt_L", "Volt_R", "PWM_L", "PWM_R", "PWM_L_pct", "PWM_R_pct",
    "OmR_plant", "OmL_plant", "OmR_enc", "OmL_enc", "Drift_m",
]


class MasterNode(Node):
    def __init__(self):
        super().__init__("master_node")

        # ── Modul (hardware + kontrol) ──
        self.enc = Encoders()
        self.motors = Motors()
        self.power = PowerMonitor()
        self.traj = DiamondTrajectory()
        self.kbbc = KBBC()
        self.inner = InnerLoop()

        self.period = self.traj.period
        self.total_time = self.period * C.N_PUTARAN

        # ── State odometry ──
        if C.START_ON_PATH:                       # Option B: mulai di sudut 1, sinkron
            self.pos_x, self.pos_y, self.pos_theta = self.traj.start_state()
        else:                                     # Option A: mulai di pusat, heading timur
            self.pos_x, self.pos_y, self.pos_theta = 0.0, 0.0, 0.0
        self.prev_cnt_R = 0
        self.prev_cnt_L = 0

        # ── State trajektori ──
        self.t_traj = 0.0
        self.reached = C.START_ON_PATH            # Option B sudah "tertangkap"

        # ── State command ──
        self.v_cmd_prev = 0.0
        self.w_cmd_prev = 0.0

        # ── Daya ──
        self.v_batt = self.power.v_nominal
        self.i_batt = 0.0

        # ── Log ──
        self.log_rows = []
        self.n_loops = 0
        self.finished = False
        self.control_started = False
        self.t_init = time.perf_counter()
        self.t_start = self.t_init                # diperbarui saat kontrol mulai

        # ── Publisher state (LabVIEW/monitoring nanti) ──
        self.pub = None
        if C.PUBLISH_STATE:
            self.pub = self.create_publisher(Float32MultiArray, "jetbot/state", 10)

        # ── Banner ──
        mode = "OPTION B (mulai SINKRON di sudut 1, heading 135°)" if C.START_ON_PATH \
            else "OPTION A (mulai di PUSAT, PURSUIT rabbit — spt Fig 6)"
        self.get_logger().info("=== MASTER NODE KBBC DIAMOND ===")
        self.get_logger().info("Mode: %s" % mode)
        self.get_logger().info("Gain: Kx=%.2f Ky=%.2f Kth=%.2f K_direct=%.2f" %
                               (self.kbbc.Kx, self.kbbc.Ky, self.kbbc.Kth, self.kbbc.Kdirect))
        self.get_logger().info("Diamond k=%.2fm v_edge=%.2f periode=%.1fs total=%.1fs (%.1f putaran)" %
                               (self.traj.k, self.traj.v_edge_max, self.period, self.total_time, C.N_PUTARAN))
        self.get_logger().info("V_batt awal=%.2fV  speed_cap=%s  batt_comp=%s  aim_off=%s" %
                               (self.v_batt, C.USE_SPEED_CAP, C.USE_BATTERY_COMP, C.USE_AIM_OFF))
        if self.power.ok and self.v_batt < C.LOW_BATT_WARN_V:
            self.get_logger().warn("!! BATERAI RENDAH (%.2fV < %.2fV) — hasil bisa tak konsisten / comp mendekati mentok. Sebaiknya charge dulu." %
                                   (self.v_batt, C.LOW_BATT_WARN_V))
        if C.START_ON_PATH:
            self.get_logger().info(">> Taruh robot di SUDUT 1 (kanan), menghadap sudut 2.")
        else:
            self.get_logger().info(">> Taruh robot di PUSAT (0,0), menghadap +x (timur).")
        self.get_logger().info(">> MULAI dalam %.0f detik..." % C.START_DELAY_S)

        self.enc.reset()
        # Timer 100 Hz
        self.timer = self.create_timer(C.DT, self.control_step)

    # ════════════════════════════════════════════════════════
    def control_step(self):
        if self.finished:
            return

        t_now = time.perf_counter()

        # ── Hitung mundur (pengganti input() yg memblokir) ──
        if not self.control_started:
            if (t_now - self.t_init) < C.START_DELAY_S:
                self.motors.stop()
                return
            self.control_started = True
            self.t_start = t_now
            self.enc.reset()
            self.prev_cnt_R, self.prev_cnt_L = 0, 0
            self.get_logger().info(">> JALAN!")

        real_elapsed = t_now - self.t_start
        if self.t_traj >= self.total_time:
            self._finish(real_elapsed)
            return

        # 1. ODOMETRY (feedback)
        cnt_R, cnt_L = self.enc.get_counts()
        d_cnt_R = cnt_R - self.prev_cnt_R
        d_cnt_L = cnt_L - self.prev_cnt_L
        self.prev_cnt_R, self.prev_cnt_L = cnt_R, cnt_L
        dd_R = d_cnt_R * C.M_PER_PULSE
        dd_L = d_cnt_L * C.M_PER_PULSE
        ds = (dd_R + dd_L) / 2.0
        dth = (dd_R - dd_L) / C.WHEELBASE_W
        th_mid = self.pos_theta + dth / 2.0
        self.pos_x += ds * math.cos(th_mid)
        self.pos_y += ds * math.sin(th_mid)
        self.pos_theta += dth

        # 2. REFERENCE
        xr, yr, thr, vr, wr = self.traj.get_state(self.t_traj)

        # 2b. PURSUIT REACHING (Option A): heading SELALU ke rabbit sampai tertangkap
        if not self.reached:
            pos_err_g = math.hypot(xr - self.pos_x, yr - self.pos_y)
            if pos_err_g > C.PURSUIT_THRESH:
                thr = math.atan2(yr - self.pos_y, xr - self.pos_x)
            else:
                self.reached = True

        # 3. KBBC + K_direct
        v_cmd, w_cmd, ex, ey, eth = self.kbbc.compute(
            xr, yr, thr, vr, wr, self.pos_x, self.pos_y, self.pos_theta)

        # 3a. ALIGN-GATE saat jauh dari lintasan (fase reaching)
        pos_err = math.hypot(ex, ey)
        if pos_err > 0.15:
            v_cmd = v_cmd * max(0.0, math.cos(eth))

        # 3b. Maju waktu trajektori (DWELL OFF -> selalu maju)
        self.t_traj += C.DT

        # 4. RATE LIMITER + SATURASI
        dv_max = C.A_LIN_MAX * C.DT
        dw_max = C.A_ANG_MAX * C.DT
        v_cmd = max(self.v_cmd_prev - dv_max, min(self.v_cmd_prev + dv_max, v_cmd))
        w_cmd = max(self.w_cmd_prev - dw_max, min(self.w_cmd_prev + dw_max, w_cmd))
        v_cmd = max(C.V_CMD_MIN, min(C.V_CMD_MAX, v_cmd))
        w_cmd = max(C.W_CMD_MIN, min(C.W_CMD_MAX, w_cmd))

        # 4b. ARC-PIVOT (hanya di sudut |eθ|>25°)
        if C.ARC_PIVOT_ENABLE and abs(math.degrees(eth)) > C.ARC_PIVOT_ETH_DEG:
            v_min_turn = abs(w_cmd) * C.L_HALF + (C.V_INNER_MIN if C.USE_GENTLE_CORNER else 0.0)
            if v_cmd < v_min_turn:
                v_cmd = min(v_min_turn, C.V_CMD_MAX)
        self.v_cmd_prev, self.w_cmd_prev = v_cmd, w_cmd

        # 5. INVERSE KINEMATICS (+ speed cap)
        omR_ref, omL_ref, vR_ref, vL_ref = inverse_kinematics(v_cmd, w_cmd)
        if C.USE_SPEED_CAP:
            peak = max(abs(vR_ref), abs(vL_ref))
            if peak > C.V_CAP:
                sc = C.V_CAP / peak
                omR_ref *= sc; omL_ref *= sc; vR_ref *= sc; vL_ref *= sc

        # 6. INNER LOOP (FF + PID)
        omR_raw, omL_raw = self.enc.get_omega()
        thr_R, thr_L, omR_lpf, omL_lpf = self.inner.step(
            omR_ref, omL_ref, vR_ref, vL_ref, eth, w_cmd, omR_raw, omL_raw, self.v_batt)

        # ── TULIS MOTOR ──
        self.motors.set(thr_R, thr_L)

        # 7. Tracking + kecepatan aktual + daya
        err_dist = math.hypot(xr - self.pos_x, yr - self.pos_y)
        v_rob = (omR_lpf + omL_lpf) / 2.0 * C.R_WHEEL
        w_rob = (omR_lpf - omL_lpf) * C.R_WHEEL / C.WHEELBASE_W
        if self.n_loops % 10 == 0:
            self.v_batt, self.i_batt = self.power.read()
        volt_R = thr_R * self.v_batt
        volt_L = thr_L * self.v_batt
        pwm_R_pct = abs(thr_R) * 100.0
        pwm_L_pct = abs(thr_L) * 100.0

        # 8. LOG (25 kolom — _true=_est proxy, _plant=_enc)
        self.log_rows.append([
            round(self.t_traj, 4),
            round(self.pos_x, 4), round(self.pos_y, 4), round(self.pos_theta, 4),
            round(self.pos_x, 4), round(self.pos_y, 4), round(self.pos_theta, 4),
            round(v_rob, 4), round(w_rob, 4),
            round(ex, 4), round(ey, 4), round(eth, 4),
            round(vr, 4), round(wr, 4),
            round(volt_L, 3), round(volt_R, 3),
            round(thr_L, 4), round(thr_R, 4),
            round(pwm_L_pct, 1), round(pwm_R_pct, 1),
            round(omR_lpf, 3), round(omL_lpf, 3),
            round(omR_lpf, 3), round(omL_lpf, 3),
            round(err_dist, 4),
        ])

        # 9. Publish state (LabVIEW/monitoring nanti)
        if self.pub is not None:
            msg = Float32MultiArray()
            msg.data = [float(self.t_traj), float(self.pos_x), float(self.pos_y),
                        float(self.pos_theta), float(v_rob), float(w_rob),
                        float(ex), float(ey), float(eth),
                        float(vr), float(wr), float(self.v_batt),
                        1.0 if self.reached else 0.0]
            self.pub.publish(msg)

        # 10. Progres
        self.n_loops += 1
        if self.n_loops % C.PRINT_EVERY == 0:
            self.get_logger().info(
                "t=%5.1f x=%+.2f y=%+.2f th=%+.2f eth=%+.1f° drift=%4.1fcm reached=%s Vb=%.1fV" % (
                    self.t_traj, self.pos_x, self.pos_y, self.pos_theta,
                    math.degrees(eth), err_dist * 100.0, self.reached, self.v_batt))

    # ════════════════════════════════════════════════════════
    def _finish(self, real_elapsed):
        self.finished = True
        self.motors.stop()
        path = self._save_csv()
        self.get_logger().info("SELESAI %.1f putaran (real %.1fs, traj %.1fs)" %
                               (C.N_PUTARAN, real_elapsed, self.t_traj))
        if path:
            self.get_logger().info("Log CSV: %s" % path)
        # minta shutdown
        raise SystemExit

    def _save_csv(self):
        try:
            os.makedirs(C.LOG_DIR, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            tag = "optionB" if C.START_ON_PATH else "optionA"
            path = os.path.join(C.LOG_DIR, "log_%s_%s.csv" % (tag, stamp))
            with open(path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(CSV_HEADER)
                w.writerows(self.log_rows)
            return path
        except Exception as e:
            self.get_logger().error("Gagal simpan CSV (%s)" % e)
            return None

    def shutdown(self):
        try:
            self.motors.stop()
        except Exception:
            pass
        try:
            self.enc.cleanup()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = MasterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
