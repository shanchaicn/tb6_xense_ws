import sys
import time
from typing import Optional, List, Dict

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from xensesdk import Sensor
from xensegripper import XenseGripper
from xense_gripper.slip_detection import (
    SlipDetector, SlipResult, StiffnessEstimator, CalibrationResult,
)
from xense_gripper.sensor_display import SensorDisplay, create_sensor, read_sensor_6d


# ===================== 用户需根据实际情况修改的参数 =====================
GRIPPER_MAC_ADDR = "b6cb8bcf418c"

SENSOR_A_SERIAL = "OG000709"
SENSOR_B_SERIAL = "OG000716"
SENSOR_A_IP: Optional[str] = "192.168.66.2"
SENSOR_B_IP: Optional[str] = "192.168.66.2"

SAFE_STIFFNESS = 0.10        # 刚度（越小越软，0.1 ~ 0.5 建议区间）
SAFE_SPEED = 10.0            # mm/s
GRIPPER_FMAX = 15.0          # N，夹爪硬件层力限
GRIP_FORCE_LIMIT = 30.0      # N，夹爪自身力安全上限

# ── 三阶段力阈值 ──
F_CONTACT = 0.1              # N，微力接触阈值（快速→精细切换）
F_SOFT_MAX = 1.0             # N，传感器合力软上限（停止闭合）
F_HARD_MAX = 5.0             # N，传感器合力硬上限（紧急张开）

# ── 阶段一：快速逼近 ──
FAST_STEP = 3.0              # mm，减小步长降低惯性冲击
FAST_TIMEOUT = 0.8           # s，每步最大等待
FAST_INTERVAL = 0.033        # s，~30Hz

# ── 阶段二：精细闭合 ──
FINE_STEP = 1              # mm，微力后极小步长
FINE_INTERVAL = 0.033        # s，~30Hz
FINE_SETTLE_TIME = 0.3       # s，刹车后等力稳定

# ── 阶段三：保持 ──
HOLD_TIME_MAX = 15.0         # s
HOLD_RETREAT = 1           # mm，力过大时微退
HOLD_ADVANCE = 1          # mm，力过小时微进
F_HOLD_LOW = 0.3             # N，保持力下限（低于此微进防滑）
HOLD_INTERVAL = 0.033        # s，~30Hz

OPEN_POS = 80.0              # mm
SOFT_GRASP_MIN_POS = 20.0    # mm
SOFT_GRASP_MAX_POS = 50.0    # mm

POS_MAX_STEP = 15.0          # mm
POS_ALPHA = 0.3
# =======================================================================


def _read_marker_2d(sensor: Optional[Sensor]):
    if sensor is None:
        return None
    try:
        return sensor.selectSensorInfo(Sensor.OutputType.Marker2D)
    except Exception:
        return None


def _new_logs() -> Dict[str, list]:
    return {
        "t": [], "pos_raw": [], "pos": [], "target": [], "phase": [],
        "gripper_force": [],
        "rf_a": [], "rf_b": [],
        "slip_a": [], "slip_b": [],
        "ratio_a": [], "ratio_b": [],
        "mvel_a": [], "mvel_b": [],
        "frate_a": [], "frate_b": [],
        "stiffness": [],
    }


def _log_frame(
    logs: Dict[str, list],
    now: float, raw_pos: float, p_val: float, target: float,
    phase: str, gf_val: float,
    rf_a: np.ndarray, rf_b: np.ndarray,
    slip_a: SlipResult, slip_b: SlipResult,
    stiffness: float,
):
    logs["t"].append(now)
    logs["pos_raw"].append(raw_pos)
    logs["pos"].append(p_val)
    logs["target"].append(target)
    logs["phase"].append(phase)
    logs["gripper_force"].append(gf_val)
    logs["rf_a"].append(rf_a.tolist() if hasattr(rf_a, "tolist") else list(rf_a))
    logs["rf_b"].append(rf_b.tolist() if hasattr(rf_b, "tolist") else list(rf_b))
    logs["slip_a"].append(slip_a.is_slip)
    logs["slip_b"].append(slip_b.is_slip)
    logs["ratio_a"].append(slip_a.force_ratio)
    logs["ratio_b"].append(slip_b.force_ratio)
    logs["mvel_a"].append(slip_a.marker_mean_vel)
    logs["mvel_b"].append(slip_b.marker_mean_vel)
    logs["frate_a"].append(slip_a.force_rate)
    logs["frate_b"].append(slip_b.force_rate)
    logs["stiffness"].append(stiffness)


def _shade_phases(ax, t_log: list, phase_log: list):
    if not t_log:
        return
    phase_colors = {
        "fast": "C3", "fine": "C0", "settle": "C1",
        "calibration": "C4", "hold": "C2",
    }
    added_labels: set = set()
    prev = phase_log[0]
    start_t = t_log[0]
    for i in range(1, len(t_log)):
        if phase_log[i] != prev:
            lbl = prev if prev not in added_labels else None
            ax.axvspan(start_t, t_log[i], alpha=0.07,
                       color=phase_colors.get(prev, "gray"), label=lbl)
            if lbl:
                added_labels.add(prev)
            prev = phase_log[i]
            start_t = t_log[i]
    lbl = prev if prev not in added_labels else None
    ax.axvspan(start_t, t_log[-1], alpha=0.07,
               color=phase_colors.get(prev, "gray"), label=lbl)


def _save_debug_plots(logs: Dict[str, list]) -> None:
    t_log = logs["t"]
    if not t_log:
        return

    rf_a_log = logs["rf_a"]
    rf_b_log = logs["rf_b"]
    fz_a = [r[2] for r in rf_a_log]
    fz_b = [r[2] for r in rf_b_log]
    fz_combined = [abs(a) + abs(b) for a, b in zip(fz_a, fz_b)]

    csv_path = "soft_grasp_debug_log.csv"
    try:
        with open(csv_path, "w", encoding="utf-8") as f:
            f.write(
                "time_s,pos_raw_mm,position_mm,target_mm,phase,gripper_force,"
                "Fx_A,Fy_A,Fz_A,Tx_A,Ty_A,Tz_A,"
                "Fx_B,Fy_B,Fz_B,Tx_B,Ty_B,Tz_B,"
                "slip_A,slip_B,ratio_A,ratio_B,"
                "marker_vel_A,marker_vel_B,force_rate_A,force_rate_B,"
                "stiffness\n"
            )
            for i in range(len(t_log)):
                a = rf_a_log[i]
                b = rf_b_log[i]
                f.write(
                    f"{t_log[i]:.4f},{logs['pos_raw'][i]:.3f},{logs['pos'][i]:.3f},"
                    f"{logs['target'][i]:.3f},{logs['phase'][i]},{logs['gripper_force'][i]:.4f},"
                    f"{a[0]:.4f},{a[1]:.4f},{a[2]:.4f},{a[3]:.4f},{a[4]:.4f},{a[5]:.4f},"
                    f"{b[0]:.4f},{b[1]:.4f},{b[2]:.4f},{b[3]:.4f},{b[4]:.4f},{b[5]:.4f},"
                    f"{int(logs['slip_a'][i])},{int(logs['slip_b'][i])},"
                    f"{logs['ratio_a'][i]:.4f},{logs['ratio_b'][i]:.4f},"
                    f"{logs['mvel_a'][i]:.4f},{logs['mvel_b'][i]:.4f},"
                    f"{logs['frate_a'][i]:.4f},{logs['frate_b'][i]:.4f},"
                    f"{logs['stiffness'][i]:.4f}\n"
                )
        print(f"\n[DEBUG] 已保存调试日志到 {csv_path}  ({len(t_log)} 帧)")
    except Exception as e:
        print(f"[WARN] 保存调试 CSV 失败: {e}", file=sys.stderr)

    try:
        fig, axes = plt.subplots(7, 1, figsize=(12, 24), sharex=True)
        ax1, ax2, ax3, ax4, ax5, ax6, ax7 = axes

        ax1.plot(t_log, logs["pos_raw"], alpha=0.35, label="pos raw (mm)")
        ax1.plot(t_log, logs["pos"], label="pos filtered (mm)")
        ax1.plot(t_log, logs["target"], "--", label="target (mm)", alpha=0.6)
        ax1.set_ylabel("Position (mm)")
        ax1.set_title("Soft Grasp Debug — 3-Phase Chip Strategy")
        ax1.grid(True); ax1.legend()
        _shade_phases(ax1, t_log, logs["phase"])

        ax2.plot(t_log, fz_a, label="Fz_A (sensor A)")
        ax2.plot(t_log, fz_b, label="Fz_B (sensor B)")
        ax2.plot(t_log, fz_combined, "k-", alpha=0.5, label="|Fz_A|+|Fz_B|")
        ax2.axhline(F_CONTACT, color="green", linestyle=":", label=f"F_CONTACT={F_CONTACT}")
        ax2.axhline(F_SOFT_MAX, color="orange", linestyle="--", label=f"F_SOFT_MAX={F_SOFT_MAX}")
        ax2.axhline(F_HARD_MAX, color="red", linestyle="--", label=f"F_HARD_MAX={F_HARD_MAX}")
        ax2.set_ylabel("Sensor Fz (N)")
        ax2.grid(True); ax2.legend()
        _shade_phases(ax2, t_log, logs["phase"])

        ax3.plot(t_log, logs["gripper_force"], color="tab:red", label="gripper force (N)")
        ax3.axhline(GRIP_FORCE_LIMIT, color="red", linestyle="--", alpha=0.5,
                     label=f"GRIP_LIMIT={GRIP_FORCE_LIMIT}")
        ax3.set_ylabel("Gripper Force (N)")
        ax3.grid(True); ax3.legend()

        ax4.plot(t_log, [r[0] for r in rf_a_log], label="Fx_A")
        ax4.plot(t_log, [r[1] for r in rf_a_log], label="Fy_A")
        ax4.plot(t_log, fz_a, label="Fz_A")
        ax4.plot(t_log, [r[3] for r in rf_a_log], "--", label="Tx_A")
        ax4.plot(t_log, [r[4] for r in rf_a_log], "--", label="Ty_A")
        ax4.plot(t_log, [r[5] for r in rf_a_log], "--", label="Tz_A")
        ax4.set_ylabel("Sensor A 6D")
        ax4.grid(True); ax4.legend(ncol=2, fontsize="small")

        ax5.plot(t_log, [r[0] for r in rf_b_log], label="Fx_B")
        ax5.plot(t_log, [r[1] for r in rf_b_log], label="Fy_B")
        ax5.plot(t_log, fz_b, label="Fz_B")
        ax5.plot(t_log, [r[3] for r in rf_b_log], "--", label="Tx_B")
        ax5.plot(t_log, [r[4] for r in rf_b_log], "--", label="Ty_B")
        ax5.plot(t_log, [r[5] for r in rf_b_log], "--", label="Tz_B")
        ax5.set_ylabel("Sensor B 6D")
        ax5.grid(True); ax5.legend(ncol=2, fontsize="small")

        ax6.plot(t_log, logs["ratio_a"], label="Ft/Fn A")
        ax6.plot(t_log, logs["ratio_b"], label="Ft/Fn B", alpha=0.7)
        ax6_r = ax6.twinx()
        ax6_r.plot(t_log, logs["mvel_a"], "--", color="tab:green", label="MarkerVel A")
        ax6_r.plot(t_log, logs["mvel_b"], "--", color="tab:olive", label="MarkerVel B", alpha=0.7)
        ax6_r.set_ylabel("Marker Vel (px/frame)")
        slip_a_int = [int(s) for s in logs["slip_a"]]
        slip_b_int = [int(s) for s in logs["slip_b"]]
        ax6.fill_between(t_log, 0, slip_a_int, alpha=0.2, color="red",
                         label="Slip A", step="post")
        ax6.fill_between(t_log, 0, slip_b_int, alpha=0.2, color="blue",
                         label="Slip B", step="post")
        ax6.set_ylabel("Force Ratio / Slip")
        lines1, labels1 = ax6.get_legend_handles_labels()
        lines2, labels2 = ax6_r.get_legend_handles_labels()
        ax6.legend(lines1 + lines2, labels1 + labels2, ncol=3, fontsize="small")
        ax6.grid(True)
        _shade_phases(ax6, t_log, logs["phase"])

        ax7.plot(t_log, logs["stiffness"], color="tab:purple", label="stiffness (N/mm)")
        ax7.set_xlabel("Time (s)")
        ax7.set_ylabel("Stiffness (N/mm)")
        ax7.grid(True); ax7.legend()

        plt.tight_layout()
        png_path = "soft_grasp_debug_plot.png"
        fig.savefig(png_path, dpi=150)
        plt.close(fig)
        print(f"[DEBUG] 已保存调试曲线到 {png_path}")
    except Exception as e:
        print(f"[WARN] 保存调试曲线失败: {e}", file=sys.stderr)


# ── 安全检查（带详细超限信息） ──────────────────────────────────

def _check_safety(gf_val: float, f_val: float, fz_a: float, fz_b: float,
                   phase: str) -> Optional[str]:
    """检查是否超出安全限制，返回详细告警字符串或 None。"""
    if abs(gf_val) >= GRIP_FORCE_LIMIT:
        excess = abs(gf_val) - GRIP_FORCE_LIMIT
        return (
            f"[{phase}] 夹爪力超限！ gf={gf_val:+.2f}N，"
            f"限制={GRIP_FORCE_LIMIT}N，超出 {excess:.2f}N (+{excess/GRIP_FORCE_LIMIT*100:.0f}%)"
        )
    if f_val >= F_HARD_MAX:
        excess = f_val - F_HARD_MAX
        return (
            f"[{phase}] 传感器合力超限！ |Σ|={f_val:.3f}N (Fz_A={fz_a:+.3f}, Fz_B={fz_b:+.3f})，"
            f"限制={F_HARD_MAX}N，超出 {excess:.3f}N (+{excess/F_HARD_MAX*100:.0f}%)"
        )
    return None


# ── 状态读取 ────────────────────────────────────────────────────

def _read_state(gripper, sensor_a, sensor_b, pos_filt, total_start):
    """读取夹爪 + 双传感器，返回 tuple 或 None。"""
    status = gripper.get_gripper_status()
    if not isinstance(status, dict):
        return None

    pos = status.get("position", None)
    gripper_f = status.get("force", None)
    now = time.time() - total_start

    try:
        raw_pos = float(pos) if pos is not None else 0.0
    except Exception:
        raw_pos = 0.0
    if pos_filt is None:
        pos_filt = raw_pos
    else:
        if abs(raw_pos - pos_filt) > POS_MAX_STEP:
            raw_pos = pos_filt
        pos_filt = POS_ALPHA * raw_pos + (1.0 - POS_ALPHA) * pos_filt
    p_val = pos_filt

    try:
        gf_val = float(gripper_f) if gripper_f is not None else 0.0
    except Exception:
        gf_val = 0.0

    rf_a = read_sensor_6d(sensor_a)
    rf_b = read_sensor_6d(sensor_b)
    fz_a = float(rf_a[2])
    fz_b = float(rf_b[2])
    f_val = abs(fz_a) + abs(fz_b)

    return (p_val, gf_val, f_val, fz_a, fz_b, rf_a, rf_b, raw_pos, now, pos_filt)


def run_soft_grasp_demo():
    # 1. 连接传感器
    print(f"连接传感器 A: {SENSOR_A_SERIAL} ...")
    sensor_a = create_sensor(SENSOR_A_SERIAL, SENSOR_A_IP)
    if sensor_a is None:
        print("[ERROR] 主传感器 A 连接失败，退出。")
        return
    sensor_b = create_sensor(SENSOR_B_SERIAL, SENSOR_B_IP)

    # 2. 滑动检测器 + 刚度估计
    slip_det_a = SlipDetector(friction_coeff=1.5, marker_vel_thresh=5.0, force_rate_thresh=10.0)
    slip_det_b = SlipDetector(friction_coeff=1.5, marker_vel_thresh=5.0, force_rate_thresh=10.0)
    stiff_est = StiffnessEstimator()

    log_slip_a = SlipDetector(friction_coeff=1.5, marker_vel_thresh=5.0, force_rate_thresh=10.0)
    log_slip_b = SlipDetector(friction_coeff=1.5, marker_vel_thresh=5.0, force_rate_thresh=10.0)

    # 3. OpenCV 显示
    display = SensorDisplay(sensor_a, sensor_b, slip_det_a=slip_det_a, slip_det_b=slip_det_b)
    display.start()
    print("已启动传感器画面 + 滑动检测显示线程（按窗口中 q 可关闭画面）。")

    # 4. 连接夹爪
    print(f"连接夹爪，MAC = {GRIPPER_MAC_ADDR} ...")
    gripper = XenseGripper.create(mac_addr=GRIPPER_MAC_ADDR)
    print("夹爪连接成功，先打开到安全位置 ...")
    gripper.set_position(OPEN_POS, vmax=SAFE_SPEED, fmax=GRIPPER_FMAX)
    time.sleep(1.0)

    # 5. 日志
    logs = _new_logs()
    _empty_slip = SlipResult()

    def _safe_open():
        for _ in range(3):
            try:
                gripper.set_position(OPEN_POS, vmax=SAFE_SPEED, fmax=GRIPPER_FMAX)
                time.sleep(1.5)
                return
            except Exception:
                time.sleep(0.5)

    try:
      try:
        with gripper.mode(XenseGripper.ControlMode.SAFE, serial_number=SENSOR_A_SERIAL):
            print(f"设置 SAFE 控制刚度 stiffness = {SAFE_STIFFNESS}")
            gripper.set_control_param(stiffness=SAFE_STIFFNESS)

            total_start = time.time()
            pos_filt: Optional[float] = None
            target = OPEN_POS
            emergency = False
            stiffness_val = 0.0

            # ══════════════════════════════════════════════════════
            #  阶段一：快速逼近
            # ══════════════════════════════════════════════════════
            print(f"\n{'='*60}")
            print(f"  阶段一：快速逼近（步长 {FAST_STEP}mm，接触阈值 {F_CONTACT}N）")
            print(f"{'='*60}")

            contact_detected = False
            while target > SOFT_GRASP_MIN_POS and not contact_detected:
                target = max(target - FAST_STEP, SOFT_GRASP_MIN_POS)
                print(f"\n[快速] → {target:.1f} mm ...")
                gripper.set_position(target)

                step_start = time.time()
                while time.time() - step_start < FAST_TIMEOUT:
                    state = _read_state(gripper, sensor_a, sensor_b, pos_filt, total_start)
                    if state is None:
                        time.sleep(FAST_INTERVAL)
                        continue
                    p_val, gf_val, f_val, fz_a, fz_b, rf_a, rf_b, raw_pos, now, pos_filt = state
                    stiff_est.feed(p_val, f_val)
                    res_a = log_slip_a.update(rf_a, None, time.time())
                    res_b = log_slip_b.update(rf_b, None, time.time())
                    _log_frame(logs, now, raw_pos, p_val, target, "fast", gf_val,
                               rf_a, rf_b, res_a, res_b, 0.0)

                    print(
                        f"\r  pos:{p_val:6.2f} |Σ|:{f_val:.4f} grip:{gf_val:+.2f}",
                        end="", flush=True,
                    )

                    alarm = _check_safety(gf_val, f_val, fz_a, fz_b, "快速逼近")
                    if alarm:
                        print(f"\n[安全] {alarm}")
                        print(f"[安全] 紧急张开夹爪！")
                        gripper.set_position(OPEN_POS)
                        emergency = True
                        break

                    if f_val >= F_CONTACT:
                        # 立即刹车：命令夹爪停在当前位置
                        brake_pos = p_val
                        gripper.set_position(brake_pos)
                        print(f"\n[快速] 接触！|Σ|={f_val:.4f}N >= {F_CONTACT}N，"
                              f"刹车停在 {brake_pos:.2f}mm（原目标 {target:.1f}mm）")
                        target = brake_pos
                        contact_detected = True
                        break

                    time.sleep(FAST_INTERVAL)

                if emergency:
                    break

            if emergency:
                _save_debug_plots(logs)
                return

            # ── 刹车后等力稳定 ──
            if contact_detected:
                print(f"[快速] 等待 {FINE_SETTLE_TIME}s 力稳定 ...")
                settle_start = time.time()
                while time.time() - settle_start < FINE_SETTLE_TIME:
                    state = _read_state(gripper, sensor_a, sensor_b, pos_filt, total_start)
                    if state is not None:
                        p_val, gf_val, f_val, fz_a, fz_b, rf_a, rf_b, raw_pos, now, pos_filt = state
                        res_a = log_slip_a.update(rf_a, None, time.time())
                        res_b = log_slip_b.update(rf_b, None, time.time())
                        _log_frame(logs, now, raw_pos, p_val, target, "settle", gf_val,
                                   rf_a, rf_b, res_a, res_b, 0.0)
                        print(
                            f"\r  稳定中 pos:{p_val:6.2f} |Σ|:{f_val:.4f} Fz_A:{fz_a:+.3f} Fz_B:{fz_b:+.3f}",
                            end="", flush=True,
                        )

                        alarm = _check_safety(gf_val, f_val, fz_a, fz_b, "稳定等待")
                        if alarm:
                            print(f"\n[安全] {alarm}")
                            print(f"[安全] 紧急张开夹爪！")
                            gripper.set_position(OPEN_POS)
                            _save_debug_plots(logs)
                            return
                    time.sleep(FINE_INTERVAL)
                print()

            # ══════════════════════════════════════════════════════
            #  阶段二：精细闭合
            # ══════════════════════════════════════════════════════
            print(f"\n{'='*60}")
            print(f"  阶段二：精细闭合（步长 {FINE_STEP}mm，30Hz，停止力 {F_SOFT_MAX}N）")
            print(f"{'='*60}")

            grasp_ok = False
            while target > SOFT_GRASP_MIN_POS:
                target = max(target - FINE_STEP, SOFT_GRASP_MIN_POS)
                gripper.set_position(target)

                for _ in range(10):
                    state = _read_state(gripper, sensor_a, sensor_b, pos_filt, total_start)
                    if state is None:
                        time.sleep(FINE_INTERVAL)
                        continue
                    p_val, gf_val, f_val, fz_a, fz_b, rf_a, rf_b, raw_pos, now, pos_filt = state
                    stiff_est.feed(p_val, f_val)
                    res_a = log_slip_a.update(rf_a, None, time.time())
                    res_b = log_slip_b.update(rf_b, None, time.time())
                    _log_frame(logs, now, raw_pos, p_val, target, "fine", gf_val,
                               rf_a, rf_b, res_a, res_b, 0.0)

                    print(
                        f"\r  pos:{p_val:6.2f} Fz_A:{fz_a:+.3f} Fz_B:{fz_b:+.3f} |Σ|:{f_val:.3f} grip:{gf_val:+.2f}",
                        end="", flush=True,
                    )

                    alarm = _check_safety(gf_val, f_val, fz_a, fz_b, "精细闭合")
                    if alarm:
                        print(f"\n[安全] {alarm}")
                        print(f"[安全] 紧急张开夹爪！")
                        gripper.set_position(OPEN_POS)
                        emergency = True
                        break

                    if f_val >= F_SOFT_MAX:
                        excess_soft = f_val - F_SOFT_MAX
                        print(f"\n[精细] 达到软上限！|Σ|={f_val:.3f}N >= {F_SOFT_MAX}N "
                              f"(超出 {excess_soft:.3f}N, Fz_A={fz_a:+.3f}, Fz_B={fz_b:+.3f})")
                        grasp_ok = True
                        break

                    time.sleep(FINE_INTERVAL)

                if emergency or grasp_ok:
                    break

            if emergency:
                _save_debug_plots(logs)
                return

            # ═══ 刚度标定 ═══
            stiffness_val = stiff_est.estimate()
            hardness = StiffnessEstimator.classify(stiffness_val)
            suggested = StiffnessEstimator.suggest_params(stiffness_val)
            print(f"\n[CALIB] 刚度: k={stiffness_val:.4f} N/mm → {hardness}")
            print(f"[CALIB] 建议: {suggested}")

            active_f_soft = min(suggested.get("F_SOFT_MAX", F_SOFT_MAX), F_SOFT_MAX)
            active_f_hard = min(suggested.get("F_HARD_MAX", F_HARD_MAX), F_HARD_MAX)
            hold_retreat_val = suggested.get("HOLD_RETREAT_STEP", HOLD_RETREAT)
            print(f"[CALIB] 保持阈值: F_SOFT={active_f_soft}, F_HARD={active_f_hard}")

            # ═══ 滑动检测标定 ═══
            CALIB_FRAMES = 30
            print(f"[CALIB] 标定滑动检测（{CALIB_FRAMES} 帧）...")
            slip_det_a.start_calibration()
            slip_det_b.start_calibration()
            log_slip_a.start_calibration()
            log_slip_b.start_calibration()
            for _ in range(CALIB_FRAMES):
                now = time.time() - total_start
                calib_raw_pos = pos_filt if pos_filt is not None else 0.0
                calib_gf = 0.0
                status = gripper.get_gripper_status()
                if isinstance(status, dict):
                    _p = status.get("position", None)
                    _gf = status.get("force", None)
                    try:
                        calib_raw_pos = float(_p) if _p is not None else calib_raw_pos
                    except Exception:
                        pass
                    if pos_filt is not None and abs(calib_raw_pos - pos_filt) > POS_MAX_STEP:
                        calib_raw_pos = pos_filt
                    pos_filt = POS_ALPHA * calib_raw_pos + (1.0 - POS_ALPHA) * (pos_filt or calib_raw_pos)
                    p_val = pos_filt
                    try:
                        calib_gf = float(_gf) if _gf is not None else 0.0
                    except Exception:
                        pass

                rf_a = read_sensor_6d(sensor_a)
                rf_b = read_sensor_6d(sensor_b)
                mk_a = _read_marker_2d(sensor_a)
                mk_b = _read_marker_2d(sensor_b)

                slip_det_a.update(rf_a, mk_a, time.time())
                slip_det_b.update(rf_b, mk_b, time.time())
                res_a = log_slip_a.update(rf_a, mk_a, time.time())
                res_b = log_slip_b.update(rf_b, mk_b, time.time())

                _log_frame(logs, now, calib_raw_pos, p_val, target,
                           "calibration", calib_gf,
                           rf_a, rf_b, res_a, res_b, stiffness_val)
                time.sleep(0.05)

            cr_a = slip_det_a.finish_calibration(stiffness=stiffness_val)
            cr_b = slip_det_b.finish_calibration(stiffness=stiffness_val)
            log_slip_a.finish_calibration(stiffness=stiffness_val)
            log_slip_b.finish_calibration(stiffness=stiffness_val)
            print(f"[CALIB] A:\n{cr_a.summary()}")
            if cr_b.calibrated:
                print(f"[CALIB] B:\n{cr_b.summary()}")

            # ══════════════════════════════════════════════════════
            #  阶段三：保持（30Hz 双向力反馈）
            # ══════════════════════════════════════════════════════
            print(f"\n{'='*60}")
            print(f"  阶段三：保持 {HOLD_TIME_MAX}s（"
                  f"力>{active_f_soft}退{HOLD_RETREAT}mm，"
                  f"力<{F_HOLD_LOW}进{HOLD_ADVANCE}mm）")
            print(f"{'='*60}")

            hold_start = time.time()
            hold_target = target
            while time.time() - hold_start < HOLD_TIME_MAX:
                state = _read_state(gripper, sensor_a, sensor_b, pos_filt, total_start)
                if state is None:
                    time.sleep(HOLD_INTERVAL)
                    continue
                p_val, gf_val, f_val, fz_a, fz_b, rf_a, rf_b, raw_pos, now, pos_filt = state

                mk_a = _read_marker_2d(sensor_a)
                mk_b = _read_marker_2d(sensor_b)
                res_a = log_slip_a.update(rf_a, mk_a, time.time())
                res_b = log_slip_b.update(rf_b, mk_b, time.time())

                _log_frame(logs, now, raw_pos, p_val, hold_target, "hold", gf_val,
                           rf_a, rf_b, res_a, res_b, stiffness_val)

                alarm = _check_safety(gf_val, f_val, fz_a, fz_b, "保持")
                if alarm:
                    print(f"\n[安全] {alarm}")
                    print(f"[安全] 紧急张开夹爪！")
                    gripper.set_position(OPEN_POS)
                    _save_debug_plots(logs)
                    return

                slip_tag = ""
                if res_a.is_slip or res_b.is_slip:
                    slip_tag = " **SLIP**"

                if f_val >= active_f_soft:
                    hold_target = min(hold_target + hold_retreat_val, OPEN_POS)
                    gripper.set_position(hold_target)
                    excess_s = f_val - active_f_soft
                    print(
                        f"\r保持 |Σ|:{f_val:.3f}↑(+{excess_s:.3f}) 退→{hold_target:.1f} [{hardness}] grip:{gf_val:+.2f}{slip_tag}",
                        end="", flush=True,
                    )
                elif f_val < F_HOLD_LOW and hold_target > SOFT_GRASP_MIN_POS:
                    hold_target = max(hold_target - HOLD_ADVANCE, SOFT_GRASP_MIN_POS)
                    gripper.set_position(hold_target)
                    print(
                        f"\r保持 |Σ|:{f_val:.3f}↓ 进→{hold_target:.1f} [{hardness}] grip:{gf_val:+.2f}{slip_tag}",
                        end="", flush=True,
                    )
                else:
                    print(
                        f"\r保持 pos:{p_val:6.2f} |Σ|:{f_val:.3f} [{hardness}] grip:{gf_val:+.2f}{slip_tag}",
                        end="", flush=True,
                    )

                time.sleep(HOLD_INTERVAL)

            print("\n[SAFE] 保持结束，缓慢张开夹爪。")
            gripper.set_position(OPEN_POS)
            time.sleep(2.0)

      except KeyboardInterrupt:
        print("\n[SAFE] 检测到 Ctrl+C，立即张开夹爪 ...")
        _safe_open()
      except Exception as e:
        print(f"\n[ERROR] 出错: {e}")
        _safe_open()

    finally:
        print("确保夹爪张开 ...")
        _safe_open()

        _save_debug_plots(logs)

        print("\nSAFE 模式已退出。画面仍在显示，按窗口中 q 或 Ctrl+C 退出 ...")
        display.wait_until_closed()
        display.stop()

        print("释放资源。")
        sensor_a.release()
        if sensor_b is not None:
            sensor_b.release()


def main():
    run_soft_grasp_demo()


if __name__ == "__main__":
    main()
