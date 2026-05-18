"""
柔性抓取控制器 — 封装三阶段力控抓取为可复用 API。

用法::

    from soft_grasp_controller import SoftGraspController, GraspConfig

    ctrl = SoftGraspController(
        gripper_mac="b6cb8bcf418c",
        sensor_a_serial="OG000709",
        sensor_b_serial="OG000716",
        sensor_a_ip="192.168.66.2",
        sensor_b_ip="192.168.66.2",
    )
    ctrl.connect()

    result = ctrl.grasp()          # 阻塞至抓稳，返回抓取结果
    if result.success:
        move_arm_to(target_pose)   # 此时后台 30Hz 力反馈保持夹持
        ctrl.release()             # 到达后松开

    ctrl.save_debug_log()          # 可选：保存 CSV + PNG
    ctrl.close()                   # 释放所有资源
"""

from __future__ import annotations

import sys
import time
import threading
from dataclasses import dataclass, field
from typing import Optional, Dict, List

import numpy as np

from xensesdk import Sensor
from xensegripper import XenseGripper
from xense_gripper.slip_detection import SlipDetector, SlipResult, StiffnessEstimator
from xense_gripper.sensor_display import SensorDisplay, create_sensor, read_sensor_6d


# ═════════════════════════════════════════════════════════════════
#  配置
# ═════════════════════════════════════════════════════════════════

@dataclass
class GraspConfig:
    """抓取参数，可按物体特性调整。"""

    safe_stiffness: float = 0.10
    safe_speed: float = 10.0
    gripper_fmax: float = 15.0
    grip_force_limit: float = 25.0

    f_contact: float = 0.1
    f_soft_max: float = 1.0
    f_hard_max: float = 5.0

    fast_step: float = 3.0
    fast_timeout: float = 0.8
    fast_interval: float = 0.033

    fine_step: float = 1.0
    fine_interval: float = 0.033
    fine_settle_time: float = 0.3

    hold_retreat: float = 1.0
    hold_advance: float = 1.0
    f_hold_low: float = 0.3
    hold_interval: float = 0.033

    open_pos: float = 80.0
    min_pos: float = 20.0

    pos_max_step: float = 15.0
    pos_alpha: float = 0.3

    slip_friction_coeff: float = 1.5
    slip_marker_vel_thresh: float = 5.0
    slip_force_rate_thresh: float = 10.0


# ═════════════════════════════════════════════════════════════════
#  抓取结果
# ═════════════════════════════════════════════════════════════════

@dataclass
class GraspResult:
    """grasp() 的返回值。"""
    success: bool = False
    stiffness: float = 0.0
    hardness: str = "unknown"
    hold_position: float = 0.0
    contact_force: float = 0.0
    error: str = ""


# ═════════════════════════════════════════════════════════════════
#  内部日志
# ═════════════════════════════════════════════════════════════════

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


def _read_marker_2d(sensor: Optional[Sensor]):
    if sensor is None:
        return None
    try:
        return sensor.selectSensorInfo(Sensor.OutputType.Marker2D)
    except Exception:
        return None


# ═════════════════════════════════════════════════════════════════
#  控制器
# ═════════════════════════════════════════════════════════════════

class SoftGraspController:
    """三阶段柔性抓取控制器，支持 grasp → (外部操作) → release 模式。"""

    def __init__(
        self,
        gripper_mac: str,
        sensor_a_serial: str,
        sensor_b_serial: Optional[str] = None,
        sensor_a_ip: Optional[str] = None,
        sensor_b_ip: Optional[str] = None,
        config: Optional[GraspConfig] = None,
        show_display: bool = True,
    ):
        self._gripper_mac = gripper_mac
        self._sensor_a_serial = sensor_a_serial
        self._sensor_b_serial = sensor_b_serial
        self._sensor_a_ip = sensor_a_ip
        self._sensor_b_ip = sensor_b_ip
        self.cfg = config or GraspConfig()
        self._show_display = show_display

        self._gripper: Optional[XenseGripper] = None
        self._sensor_a: Optional[Sensor] = None
        self._sensor_b: Optional[Sensor] = None
        self._display: Optional[SensorDisplay] = None

        self._slip_det_a: Optional[SlipDetector] = None
        self._slip_det_b: Optional[SlipDetector] = None
        self._log_slip_a: Optional[SlipDetector] = None
        self._log_slip_b: Optional[SlipDetector] = None

        self._logs: Dict[str, list] = _new_logs()

        # 抓取状态
        self._worker: Optional[threading.Thread] = None
        self._grasp_done = threading.Event()      # 阶段 1-2 完成
        self._release_req = threading.Event()      # 外部请求释放
        self._worker_done = threading.Event()      # worker 完全退出
        self._emergency = threading.Event()        # 安全紧急
        self._grasp_result = GraspResult()

        # 实时状态（hold 线程更新，外部可读）
        self._lock = threading.Lock()
        self._force: float = 0.0
        self._position: float = 0.0
        self._grip_force: float = 0.0
        self._is_slipping: bool = False
        self._hold_target: float = 0.0

        self._connected = False
        self._pos_filt: Optional[float] = None
        self._total_start: float = 0.0

    # ── 公开属性 ──────────────────────────────────────────────

    @property
    def is_holding(self) -> bool:
        """是否正在保持抓取（hold 循环运行中）。"""
        return self._grasp_done.is_set() and not self._release_req.is_set() and not self._emergency.is_set()

    @property
    def is_emergency(self) -> bool:
        return self._emergency.is_set()

    @property
    def force(self) -> float:
        """当前传感器合力 |Fz_A| + |Fz_B|（N）。"""
        with self._lock:
            return self._force

    @property
    def position(self) -> float:
        """当前夹爪位置（mm）。"""
        with self._lock:
            return self._position

    @property
    def grip_force(self) -> float:
        """夹爪自身力（N）。"""
        with self._lock:
            return self._grip_force

    @property
    def is_slipping(self) -> bool:
        """是否检测到滑动。"""
        with self._lock:
            return self._is_slipping

    @property
    def logs(self) -> Dict[str, list]:
        return self._logs

    # ── 连接 / 断开 ──────────────────────────────────────────

    def connect(self):
        """连接传感器 + 夹爪，启动显示（如果启用）。"""
        if self._connected:
            return

        print(f"[CTRL] 连接传感器 A: {self._sensor_a_serial} ...")
        self._sensor_a = create_sensor(self._sensor_a_serial, self._sensor_a_ip)
        if self._sensor_a is None:
            raise RuntimeError(f"传感器 A ({self._sensor_a_serial}) 连接失败")

        if self._sensor_b_serial:
            self._sensor_b = create_sensor(self._sensor_b_serial, self._sensor_b_ip)

        c = self.cfg
        self._slip_det_a = SlipDetector(
            friction_coeff=c.slip_friction_coeff,
            marker_vel_thresh=c.slip_marker_vel_thresh,
            force_rate_thresh=c.slip_force_rate_thresh,
        )
        self._slip_det_b = SlipDetector(
            friction_coeff=c.slip_friction_coeff,
            marker_vel_thresh=c.slip_marker_vel_thresh,
            force_rate_thresh=c.slip_force_rate_thresh,
        )
        self._log_slip_a = SlipDetector(
            friction_coeff=c.slip_friction_coeff,
            marker_vel_thresh=c.slip_marker_vel_thresh,
            force_rate_thresh=c.slip_force_rate_thresh,
        )
        self._log_slip_b = SlipDetector(
            friction_coeff=c.slip_friction_coeff,
            marker_vel_thresh=c.slip_marker_vel_thresh,
            force_rate_thresh=c.slip_force_rate_thresh,
        )

        if self._show_display:
            self._display = SensorDisplay(
                self._sensor_a, self._sensor_b,
                slip_det_a=self._slip_det_a, slip_det_b=self._slip_det_b,
            )
            self._display.start()
            print("[CTRL] OpenCV 显示已启动。")

        print(f"[CTRL] 连接夹爪，MAC = {self._gripper_mac} ...")
        self._gripper = XenseGripper.create(mac_addr=self._gripper_mac)
        self._gripper.set_position(self.cfg.open_pos, vmax=self.cfg.safe_speed, fmax=self.cfg.gripper_fmax)
        time.sleep(1.0)
        print("[CTRL] 夹爪已连接并打开。")

        self._connected = True

    def close(self):
        """释放所有资源。"""
        if self._worker and self._worker.is_alive():
            self._release_req.set()
            self._worker.join(timeout=5.0)

        if self._display:
            self._display.stop()
            self._display = None

        # 确保销毁所有 OpenCV 窗口
        import cv2
        try:
            cv2.destroyAllWindows()
            for _ in range(5):  # 多次 waitKey 确保事件被处理
                cv2.waitKey(1)
        except Exception:
            pass

        if self._sensor_a:
            try:
                self._sensor_a.release()
                time.sleep(0.5) # 给传感器一点时间释放
            except Exception:
                pass
            self._sensor_a = None

        if self._sensor_b:
            try:
                self._sensor_b.release()
                time.sleep(0.5)
            except Exception:
                pass
            self._sensor_b = None

        self._connected = False
        print("[CTRL] 资源已释放。")

    # ── 核心 API ─────────────────────────────────────────────

    def grasp(self, timeout: float = 30.0) -> GraspResult:
        """执行三阶段抓取（快速逼近→精细闭合→进入保持）。

        阻塞至抓取成功（进入 hold）或失败。成功后后台 30Hz 力反馈持续运行，
        外部可自由移动机械臂，完成后调用 release()。

        Args:
            timeout: 抓取阶段最大超时（秒）。

        Returns:
            GraspResult 包含 success、stiffness、hardness 等信息。
        """
        if not self._connected:
            raise RuntimeError("未连接，请先调用 connect()")

        self._grasp_done.clear()
        self._release_req.clear()
        self._worker_done.clear()
        self._emergency.clear()
        self._logs = _new_logs()
        self._grasp_result = GraspResult()
        self._pos_filt = None

        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()

        if not self._grasp_done.wait(timeout=timeout):
            self._release_req.set()
            self._worker.join(timeout=5.0)
            self._grasp_result.success = False
            self._grasp_result.error = "抓取超时"
            return self._grasp_result

        return self._grasp_result

    def release(self, timeout: float = 5.0):
        """松开夹爪，停止保持循环。阻塞至完成。"""
        if not self._worker or not self._worker.is_alive():
            self._safe_open()
            return

        print("[CTRL] 请求释放 ...")
        self._release_req.set()
        self._worker_done.wait(timeout=timeout)
        print("[CTRL] 已释放。")

    def wait_display_closed(self):
        """阻塞等待 OpenCV 窗口关闭（按 q）。"""
        if self._display:
            self._display.wait_until_closed()

    # ── 保存调试日志 ─────────────────────────────────────────

    def save_debug_log(self, csv_path: str = "soft_grasp_debug_log.csv",
                       png_path: str = "soft_grasp_debug_plot.png"):
        """保存 CSV + PNG 调试数据。"""
        _save_csv(self._logs, csv_path, self.cfg)
        _save_png(self._logs, png_path, self.cfg)

    # ── 内部方法 ─────────────────────────────────────────────

    def _safe_open(self):
        for _ in range(3):
            try:
                self._gripper.set_position(self.cfg.open_pos, vmax=self.cfg.safe_speed, fmax=self.cfg.gripper_fmax)
                time.sleep(1.5)
                return
            except Exception:
                time.sleep(0.5)

    def _read_state(self):
        """读取夹爪+传感器状态，返回 tuple 或 None。"""
        status = self._gripper.get_gripper_status()
        if not isinstance(status, dict):
            return None

        c = self.cfg
        pos = status.get("position", None)
        gripper_f = status.get("force", None)
        now = time.time() - self._total_start

        try:
            raw_pos = float(pos) if pos is not None else 0.0
        except Exception:
            raw_pos = 0.0

        if self._pos_filt is None:
            self._pos_filt = raw_pos
        else:
            if abs(raw_pos - self._pos_filt) > c.pos_max_step:
                raw_pos = self._pos_filt
            self._pos_filt = c.pos_alpha * raw_pos + (1.0 - c.pos_alpha) * self._pos_filt
        p_val = self._pos_filt

        try:
            gf_val = float(gripper_f) if gripper_f is not None else 0.0
        except Exception:
            gf_val = 0.0

        rf_a = read_sensor_6d(self._sensor_a)
        rf_b = read_sensor_6d(self._sensor_b)
        fz_a = float(rf_a[2])
        fz_b = float(rf_b[2])
        f_val = abs(fz_a) + abs(fz_b)

        with self._lock:
            self._force = f_val
            self._position = p_val
            self._grip_force = gf_val

        return (p_val, gf_val, f_val, fz_a, fz_b, rf_a, rf_b, raw_pos, now)

    def _check_safety(self, gf_val: float, f_val: float,
                      fz_a: float, fz_b: float, phase: str) -> Optional[str]:
        c = self.cfg
        if abs(gf_val) >= c.grip_force_limit:
            excess = abs(gf_val) - c.grip_force_limit
            return (f"[{phase}] 夹爪力超限！ gf={gf_val:+.2f}N，"
                    f"限制={c.grip_force_limit}N，超出 {excess:.2f}N")
        if f_val >= c.f_hard_max:
            excess = f_val - c.f_hard_max
            return (f"[{phase}] 传感器合力超限！ |Σ|={f_val:.3f}N "
                    f"(A={fz_a:+.3f}, B={fz_b:+.3f})，"
                    f"限制={c.f_hard_max}N，超出 {excess:.3f}N")
        return None

    def _worker_loop(self):
        """在独立线程中运行：SAFE 模式 → 三阶段闭合 → hold 循环 → 释放。"""
        c = self.cfg
        gripper = self._gripper
        sensor_a = self._sensor_a
        sensor_b = self._sensor_b

        try:
          try:
            with gripper.mode(XenseGripper.ControlMode.SAFE,
                              serial_number=self._sensor_a_serial):
                gripper.set_control_param(stiffness=c.safe_stiffness)
                print(f"[CTRL] SAFE 模式，stiffness={c.safe_stiffness}")

                self._total_start = time.time()
                target = c.open_pos
                stiff_est = StiffnessEstimator()
                stiffness_val = 0.0

                # ──── 阶段一：快速逼近 ────
                print(f"\n{'='*55}")
                print(f"  阶段一：快速逼近（步长 {c.fast_step}mm，阈值 {c.f_contact}N）")
                print(f"{'='*55}")

                contact = False
                while target > c.min_pos and not contact:
                    target = max(target - c.fast_step, c.min_pos)
                    gripper.set_position(target)
                    step_start = time.time()

                    while time.time() - step_start < c.fast_timeout:
                        state = self._read_state()
                        if state is None:
                            time.sleep(c.fast_interval)
                            continue
                        p_val, gf_val, f_val, fz_a, fz_b, rf_a, rf_b, raw_pos, now = state
                        stiff_est.feed(p_val, f_val)
                        res_a = self._log_slip_a.update(rf_a, None, time.time())
                        res_b = self._log_slip_b.update(rf_b, None, time.time())
                        _log_frame(self._logs, now, raw_pos, p_val, target,
                                   "fast", gf_val, rf_a, rf_b, res_a, res_b, 0.0)

                        print(f"\r  pos:{p_val:6.2f} |Σ|:{f_val:.4f} grip:{gf_val:+.2f}",
                              end="", flush=True)

                        alarm = self._check_safety(gf_val, f_val, fz_a, fz_b, "快速")
                        if alarm:
                            print(f"\n[安全] {alarm}")
                            self._abort(alarm)
                            return

                        if f_val >= c.f_contact:
                            brake_pos = p_val
                            gripper.set_position(brake_pos)
                            print(f"\n[快速] 接触！|Σ|={f_val:.4f}N，刹车 {brake_pos:.2f}mm")
                            target = brake_pos
                            contact = True
                            break

                        time.sleep(c.fast_interval)

                # 刹车稳定
                if contact:
                    settle_end = time.time() + c.fine_settle_time
                    while time.time() < settle_end:
                        state = self._read_state()
                        if state is not None:
                            p_val, gf_val, f_val, fz_a, fz_b, rf_a, rf_b, raw_pos, now = state
                            res_a = self._log_slip_a.update(rf_a, None, time.time())
                            res_b = self._log_slip_b.update(rf_b, None, time.time())
                            _log_frame(self._logs, now, raw_pos, p_val, target,
                                       "settle", gf_val, rf_a, rf_b, res_a, res_b, 0.0)
                            alarm = self._check_safety(gf_val, f_val, fz_a, fz_b, "稳定")
                            if alarm:
                                print(f"\n[安全] {alarm}")
                                self._abort(alarm)
                                return
                        time.sleep(c.fine_interval)

                # ──── 阶段二：精细闭合 ────
                print(f"\n{'='*55}")
                print(f"  阶段二：精细闭合（步长 {c.fine_step}mm，停止 {c.f_soft_max}N）")
                print(f"{'='*55}")

                grasp_ok = False
                while target > c.min_pos:
                    target = max(target - c.fine_step, c.min_pos)
                    gripper.set_position(target)

                    for _ in range(10):
                        state = self._read_state()
                        if state is None:
                            time.sleep(c.fine_interval)
                            continue
                        p_val, gf_val, f_val, fz_a, fz_b, rf_a, rf_b, raw_pos, now = state
                        stiff_est.feed(p_val, f_val)
                        res_a = self._log_slip_a.update(rf_a, None, time.time())
                        res_b = self._log_slip_b.update(rf_b, None, time.time())
                        _log_frame(self._logs, now, raw_pos, p_val, target,
                                   "fine", gf_val, rf_a, rf_b, res_a, res_b, 0.0)

                        print(f"\r  pos:{p_val:6.2f} A:{fz_a:+.3f} B:{fz_b:+.3f} "
                              f"|Σ|:{f_val:.3f} grip:{gf_val:+.2f}",
                              end="", flush=True)

                        alarm = self._check_safety(gf_val, f_val, fz_a, fz_b, "精细")
                        if alarm:
                            print(f"\n[安全] {alarm}")
                            self._abort(alarm)
                            return

                        if f_val >= c.f_soft_max:
                            print(f"\n[精细] 达到 {f_val:.3f}N >= {c.f_soft_max}N，停止。")
                            grasp_ok = True
                            break
                        time.sleep(c.fine_interval)

                    if grasp_ok:
                        break

                # 刚度标定
                stiffness_val = stiff_est.estimate()
                hardness = StiffnessEstimator.classify(stiffness_val)
                suggested = StiffnessEstimator.suggest_params(stiffness_val)
                print(f"\n[CALIB] k={stiffness_val:.4f} N/mm → {hardness}")

                active_f_soft = min(suggested.get("F_SOFT_MAX", c.f_soft_max), c.f_soft_max)
                active_f_hard = min(suggested.get("F_HARD_MAX", c.f_hard_max), c.f_hard_max)
                hold_retreat_val = suggested.get("HOLD_RETREAT_STEP", c.hold_retreat)

                # 滑动标定
                self._slip_det_a.start_calibration()
                self._slip_det_b.start_calibration()
                self._log_slip_a.start_calibration()
                self._log_slip_b.start_calibration()
                for _ in range(30):
                    now = time.time() - self._total_start
                    rf_a = read_sensor_6d(sensor_a)
                    rf_b = read_sensor_6d(sensor_b)
                    mk_a = _read_marker_2d(sensor_a)
                    mk_b = _read_marker_2d(sensor_b)
                    self._slip_det_a.update(rf_a, mk_a, time.time())
                    self._slip_det_b.update(rf_b, mk_b, time.time())
                    res_a = self._log_slip_a.update(rf_a, mk_a, time.time())
                    res_b = self._log_slip_b.update(rf_b, mk_b, time.time())

                    state = self._read_state()
                    rp = self._pos_filt or 0.0
                    gf = 0.0
                    if state:
                        rp = state[7]
                        gf = state[1]
                    _log_frame(self._logs, now, rp, self._pos_filt or 0.0, target,
                               "calibration", gf, rf_a, rf_b, res_a, res_b, stiffness_val)
                    time.sleep(0.05)

                self._slip_det_a.finish_calibration(stiffness=stiffness_val)
                self._slip_det_b.finish_calibration(stiffness=stiffness_val)
                self._log_slip_a.finish_calibration(stiffness=stiffness_val)
                self._log_slip_b.finish_calibration(stiffness=stiffness_val)

                # 填写结果
                self._grasp_result.success = True
                self._grasp_result.stiffness = stiffness_val
                self._grasp_result.hardness = hardness
                self._grasp_result.hold_position = target
                self._grasp_result.contact_force = self._force

                # 通知 grasp() 调用者：抓取完成，进入 hold
                print(f"\n[CTRL] 抓取成功！位置={target:.2f}mm，"
                      f"k={stiffness_val:.4f}，{hardness}")
                self._grasp_done.set()

                # ──── 阶段三：保持循环 ────
                hold_target = target
                self._hold_target = hold_target
                print(f"[CTRL] 进入保持，等待 release() ...")

                while not self._release_req.is_set():
                    state = self._read_state()
                    if state is None:
                        time.sleep(c.hold_interval)
                        continue
                    p_val, gf_val, f_val, fz_a, fz_b, rf_a, rf_b, raw_pos, now = state

                    mk_a = _read_marker_2d(sensor_a)
                    mk_b = _read_marker_2d(sensor_b)
                    res_a = self._log_slip_a.update(rf_a, mk_a, time.time())
                    res_b = self._log_slip_b.update(rf_b, mk_b, time.time())

                    with self._lock:
                        self._is_slipping = res_a.is_slip or res_b.is_slip

                    _log_frame(self._logs, now, raw_pos, p_val, hold_target,
                               "hold", gf_val, rf_a, rf_b, res_a, res_b, stiffness_val)

                    alarm = self._check_safety(gf_val, f_val, fz_a, fz_b, "保持")
                    if alarm:
                        print(f"\n[安全] {alarm}")
                        self._abort(alarm)
                        return

                    if f_val >= active_f_soft:
                        hold_target = min(hold_target + hold_retreat_val, c.open_pos)
                        gripper.set_position(hold_target)
                    elif f_val < c.f_hold_low and hold_target > c.min_pos:
                        hold_target = max(hold_target - c.hold_advance, c.min_pos)
                        gripper.set_position(hold_target)

                    self._hold_target = hold_target
                    time.sleep(c.hold_interval)

                # release 被请求
                print("\n[CTRL] 松开夹爪 ...")
                gripper.set_position(c.open_pos)
                time.sleep(2.0)

          except KeyboardInterrupt:
            print("\n[CTRL] Ctrl+C，张开夹爪 ...")
            self._safe_open()
          except Exception as e:
            print(f"\n[CTRL] 错误: {e}")
            self._safe_open()

        finally:
            self._safe_open()
            self._grasp_done.set()
            self._worker_done.set()

    def _abort(self, reason: str):
        """安全紧急：张开夹爪并标记。"""
        self._emergency.set()
        self._grasp_result.success = False
        self._grasp_result.error = reason
        try:
            self._gripper.set_position(self.cfg.open_pos)
        except Exception:
            pass
        self._grasp_done.set()
        self._worker_done.set()


# ═════════════════════════════════════════════════════════════════
#  调试输出
# ═════════════════════════════════════════════════════════════════

def _save_csv(logs: Dict[str, list], path: str, cfg: GraspConfig):
    t_log = logs["t"]
    if not t_log:
        return
    try:
        with open(path, "w", encoding="utf-8") as f:
            f.write(
                "time_s,pos_raw_mm,position_mm,target_mm,phase,gripper_force,"
                "Fx_A,Fy_A,Fz_A,Tx_A,Ty_A,Tz_A,"
                "Fx_B,Fy_B,Fz_B,Tx_B,Ty_B,Tz_B,"
                "slip_A,slip_B,ratio_A,ratio_B,"
                "marker_vel_A,marker_vel_B,force_rate_A,force_rate_B,"
                "stiffness\n"
            )
            for i in range(len(t_log)):
                a = logs["rf_a"][i]
                b = logs["rf_b"][i]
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
        print(f"[DEBUG] CSV → {path} ({len(t_log)} 帧)")
    except Exception as e:
        print(f"[WARN] CSV 保存失败: {e}", file=sys.stderr)


def _save_png(logs: Dict[str, list], path: str, cfg: GraspConfig):
    t_log = logs["t"]
    if not t_log:
        return
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        rf_a_log = logs["rf_a"]
        rf_b_log = logs["rf_b"]
        fz_a = [r[2] for r in rf_a_log]
        fz_b = [r[2] for r in rf_b_log]
        fz_combined = [abs(a) + abs(b) for a, b in zip(fz_a, fz_b)]

        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(12, 10), sharex=True)

        ax1.plot(t_log, logs["pos_raw"], alpha=0.35, label="pos raw")
        ax1.plot(t_log, logs["pos"], label="pos filtered")
        ax1.plot(t_log, logs["target"], "--", label="target", alpha=0.6)
        ax1.set_ylabel("Position (mm)"); ax1.grid(True); ax1.legend()
        ax1.set_title("Soft Grasp Controller Debug")

        ax2.plot(t_log, fz_a, label="Fz_A")
        ax2.plot(t_log, fz_b, label="Fz_B")
        ax2.plot(t_log, fz_combined, "k-", alpha=0.5, label="|Σ|")
        ax2.axhline(cfg.f_soft_max, color="orange", linestyle="--", label=f"soft={cfg.f_soft_max}")
        ax2.axhline(cfg.f_hard_max, color="red", linestyle="--", label=f"hard={cfg.f_hard_max}")
        ax2.set_ylabel("Sensor Fz (N)"); ax2.grid(True); ax2.legend()

        ax3.plot(t_log, logs["gripper_force"], color="tab:red", label="gripper force")
        ax3.set_xlabel("Time (s)"); ax3.set_ylabel("Gripper Force (N)")
        ax3.grid(True); ax3.legend()

        plt.tight_layout()
        fig.savefig(path, dpi=150)
        plt.close(fig)
        print(f"[DEBUG] PNG → {path}")
    except Exception as e:
        print(f"[WARN] PNG 保存失败: {e}", file=sys.stderr)
