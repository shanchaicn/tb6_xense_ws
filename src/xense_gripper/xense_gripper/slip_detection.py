"""
滑动识别模块 — 基于 Xense 触觉传感器的多信号融合滑动检测。

检测方法
--------
1. **Coulomb 力比值法**: Ft/Fn 超过摩擦系数阈值 → 即将发生滑动
2. **Marker 位移速度法**: Marker2D 帧间位移速率超限 → 表面正在发生相对运动
3. **力变化率法**: 切向力 dFt/dt 突变 → 微滑动事件

支持自动标定：接触物体后采集基线数据，自动计算阈值，适应不同硬度物体。
可独立运行进行实时检测，也可 import 到 demo 中使用。
"""

import time
from dataclasses import dataclass, field
from typing import Optional, List
from collections import deque
import os

os.environ.pop("QT_XCB_GL_INTEGRATION", None)

import cv2
import numpy as np

from xensesdk import Sensor


# ==================== 数据结构 ====================


@dataclass
class SlipResult:
    """单次检测结果"""
    is_slip: bool = False

    # Coulomb 力比值法
    force_ratio: float = 0.0        # Ft / (Fn + eps)
    force_ratio_slip: bool = False

    # Marker 位移速度法
    marker_mean_vel: float = 0.0    # 所有 marker 平均速度 (px/frame)
    marker_max_vel: float = 0.0     # 最大 marker 速度
    marker_vel_slip: bool = False

    # 力变化率法
    force_rate: float = 0.0         # dFt/dt (N/s)
    force_rate_slip: bool = False

    # 原始数据
    ft: float = 0.0                 # 切向力 sqrt(Fx²+Fy²)
    fn: float = 0.0                 # 法向力 |Fz|
    marker_vel_field: Optional[np.ndarray] = field(default=None, repr=False)


@dataclass
class CalibrationResult:
    """自动标定结果"""
    calibrated: bool = False
    n_samples: int = 0

    # 基线统计
    ratio_mean: float = 0.0
    ratio_std: float = 0.0
    marker_vel_mean: float = 0.0
    marker_vel_std: float = 0.0
    force_rate_mean: float = 0.0
    force_rate_std: float = 0.0
    fn_mean: float = 0.0

    # 自动计算的阈值
    auto_friction_coeff: float = 0.0
    auto_marker_vel_thresh: float = 0.0
    auto_force_rate_thresh: float = 0.0

    # 刚度估计
    stiffness: float = 0.0          # N/mm，接触刚度
    hardness_label: str = "unknown"  # "very_soft" / "soft" / "medium" / "hard"

    def summary(self) -> str:
        if not self.calibrated:
            return "未标定"
        return (
            f"标定完成 ({self.n_samples} samples)\n"
            f"  物体硬度: {self.hardness_label} (k={self.stiffness:.4f} N/mm)\n"
            f"  Fn 基线: {self.fn_mean:.3f} N\n"
            f"  力比值: mean={self.ratio_mean:.4f} std={self.ratio_std:.4f} → 阈值={self.auto_friction_coeff:.4f}\n"
            f"  Marker速度: mean={self.marker_vel_mean:.4f} std={self.marker_vel_std:.4f} → 阈值={self.auto_marker_vel_thresh:.4f}\n"
            f"  力变化率: mean={self.force_rate_mean:.4f} std={self.force_rate_std:.4f} → 阈值={self.auto_force_rate_thresh:.4f}"
        )


# ==================== 刚度估计 ====================


class StiffnessEstimator:
    """
    在闭合过程中估计物体接触刚度 (N/mm)。

    原理：记录 (position, Fn) 数据对，在 Fn > min_force 的接触区间
    做线性拟合，斜率 = 刚度。
    """

    def __init__(self, min_force: float = 0.02):
        self.min_force = min_force
        self._pos: List[float] = []
        self._fn: List[float] = []

    def feed(self, position_mm: float, fn_newton: float):
        """输入一个 (位置, 法向力) 数据点。"""
        if fn_newton > self.min_force:
            self._pos.append(position_mm)
            self._fn.append(fn_newton)

    def estimate(self) -> float:
        """
        返回刚度 (N/mm)。数据不足时返回 0。
        刚度 = |dFn/dPos|，夹爪闭合时 pos 减小 Fn 增大，所以取绝对值。
        """
        if len(self._pos) < 5:
            return 0.0
        pos = np.array(self._pos)
        fn = np.array(self._fn)
        try:
            coeffs = np.polyfit(pos, fn, 1)
            return abs(float(coeffs[0]))
        except Exception:
            return 0.0

    @staticmethod
    def classify(stiffness: float) -> str:
        if stiffness <= 0:
            return "unknown"
        if stiffness < 0.02:
            return "very_soft"
        if stiffness < 0.1:
            return "soft"
        if stiffness < 0.5:
            return "medium"
        return "hard"

    @staticmethod
    def suggest_params(stiffness: float) -> dict:
        """
        根据刚度自动建议抓取/力控参数。
        返回 dict 包含建议的 F_SOFT_MAX, SAFE_STIFFNESS, HOLD_RETREAT_STEP 等。
        """
        label = StiffnessEstimator.classify(stiffness)
        if label == "very_soft":
            return dict(
                F_SOFT_MAX=0.15, F_HARD_MAX=1.0,
                SAFE_STIFFNESS=0.10, HOLD_RETREAT_STEP=2.0,
                STEP_POS=5.0,
            )
        if label == "soft":
            return dict(
                F_SOFT_MAX=0.4, F_HARD_MAX=3.0,
                SAFE_STIFFNESS=0.15, HOLD_RETREAT_STEP=1.0,
                STEP_POS=8.0,
            )
        if label == "medium":
            return dict(
                F_SOFT_MAX=1.0, F_HARD_MAX=5.0,
                SAFE_STIFFNESS=0.25, HOLD_RETREAT_STEP=0.5,
                STEP_POS=10.0,
            )
        # hard
        return dict(
            F_SOFT_MAX=2.0, F_HARD_MAX=8.0,
            SAFE_STIFFNESS=0.35, HOLD_RETREAT_STEP=0.3,
            STEP_POS=10.0,
        )

    def reset(self):
        self._pos.clear()
        self._fn.clear()


# ==================== 核心检测器 ====================


class SlipDetector:
    """
    单传感器滑动检测器。每个传感器各维护一个实例。

    支持两种工作模式：
    1. **手动模式**: 使用构造时指定的固定阈值（适用于已知物体）
    2. **自动标定模式**: 调用 start_calibration() 后采集基线，
       finish_calibration() 后自动计算阈值（适用于未知物体）

    Parameters
    ----------
    friction_coeff : float
        Coulomb 摩擦系数阈值（手动模式默认值 / 标定前的回退值）。
    marker_vel_thresh : float
        Marker 平均速度阈值 (px/frame)。
    force_rate_thresh : float
        切向力变化率阈值 (N/s)。
    min_normal_force : float
        最小法向力 (N)。Fn 低于此值时跳过力比值检测。
    history_len : int
        历史队列长度。
    calib_sigma : float
        标定时阈值 = mean + calib_sigma * std。越大越不敏感。
    """

    def __init__(
        self,
        friction_coeff: float = 0.4,
        marker_vel_thresh: float = 0.8,
        force_rate_thresh: float = 2.0,
        min_normal_force: float = 0.05,
        history_len: int = 10,
        calib_sigma: float = 3.0,
    ):
        self.friction_coeff = friction_coeff
        self.marker_vel_thresh = marker_vel_thresh
        self.force_rate_thresh = force_rate_thresh
        self.min_normal_force = min_normal_force
        self.calib_sigma = calib_sigma

        self._prev_marker: Optional[np.ndarray] = None
        self._ft_history: deque = deque(maxlen=history_len)
        self._time_history: deque = deque(maxlen=history_len)

        # 标定状态
        self._calibrating = False
        self._calib_ratios: List[float] = []
        self._calib_marker_vels: List[float] = []
        self._calib_force_rates: List[float] = []
        self._calib_fns: List[float] = []
        self.calibration: Optional[CalibrationResult] = None

    def reset(self):
        """重置内部状态（例如抓取开始时调用）。"""
        self._prev_marker = None
        self._ft_history.clear()
        self._time_history.clear()

    def start_calibration(self):
        """开始标定：后续 update() 调用将收集基线统计数据。"""
        self._calibrating = True
        self._calib_ratios.clear()
        self._calib_marker_vels.clear()
        self._calib_force_rates.clear()
        self._calib_fns.clear()
        self.calibration = None

    def finish_calibration(self, stiffness: float = 0.0) -> CalibrationResult:
        """
        结束标定，根据基线数据自动计算阈值并应用。

        Parameters
        ----------
        stiffness : 外部传入的刚度估计值 (N/mm)，用于丰富标定报告。

        Returns
        -------
        CalibrationResult
        """
        self._calibrating = False
        cr = CalibrationResult()

        n = min(len(self._calib_ratios), len(self._calib_marker_vels), len(self._calib_force_rates))
        if n < 5:
            cr.calibrated = False
            cr.n_samples = n
            self.calibration = cr
            return cr

        cr.calibrated = True
        cr.n_samples = n

        ratios = np.array(self._calib_ratios[:n])
        mvels = np.array(self._calib_marker_vels[:n])
        frates = np.array(self._calib_force_rates[:n])
        fns = np.array(self._calib_fns[:n]) if self._calib_fns else np.zeros(1)

        cr.ratio_mean = float(np.mean(ratios))
        cr.ratio_std = float(np.std(ratios))
        cr.marker_vel_mean = float(np.mean(mvels))
        cr.marker_vel_std = float(np.std(mvels))
        cr.force_rate_mean = float(np.mean(frates))
        cr.force_rate_std = float(np.std(frates))
        cr.fn_mean = float(np.mean(fns))

        sigma = self.calib_sigma

        # 阈值 = 基线均值 + sigma × 标准差，但不低于合理下限
        cr.auto_friction_coeff = max(
            cr.ratio_mean + sigma * max(cr.ratio_std, 0.01),
            0.1,
        )
        cr.auto_marker_vel_thresh = max(
            cr.marker_vel_mean + sigma * max(cr.marker_vel_std, 0.01),
            0.05,
        )
        cr.auto_force_rate_thresh = max(
            cr.force_rate_mean + sigma * max(cr.force_rate_std, 0.05),
            0.2,
        )

        cr.stiffness = stiffness
        cr.hardness_label = StiffnessEstimator.classify(stiffness)

        # 应用到检测器
        self.friction_coeff = cr.auto_friction_coeff
        self.marker_vel_thresh = cr.auto_marker_vel_thresh
        self.force_rate_thresh = cr.auto_force_rate_thresh

        self.calibration = cr
        return cr

    @property
    def is_calibrating(self) -> bool:
        return self._calibrating

    @property
    def is_calibrated(self) -> bool:
        return self.calibration is not None and self.calibration.calibrated

    @property
    def calib_progress(self) -> int:
        """标定已采集的样本数。"""
        return len(self._calib_ratios)

    def update(
        self,
        force_resultant: Optional[np.ndarray],
        marker_2d: Optional[np.ndarray],
        timestamp: Optional[float] = None,
    ) -> SlipResult:
        """
        输入一帧传感器数据，返回滑动检测结果。

        标定期间也返回结果，但同时收集基线统计数据。
        """
        now = timestamp if timestamp is not None else time.time()
        result = SlipResult()

        # ---------- 1) 力解算 ----------
        if force_resultant is not None:
            rf = np.asarray(force_resultant, dtype=float).flatten()
            if rf.shape[0] < 6:
                rf = np.pad(rf, (0, 6 - rf.shape[0]))
            fx, fy, fz = float(rf[0]), float(rf[1]), float(rf[2])
            ft = np.hypot(fx, fy)
            fn = abs(fz)
            result.ft = ft
            result.fn = fn

            # Coulomb 力比值
            if fn > self.min_normal_force:
                ratio = ft / (fn + 1e-9)
                result.force_ratio = ratio
                result.force_ratio_slip = ratio > self.friction_coeff

            # 力变化率
            self._ft_history.append(ft)
            self._time_history.append(now)
            if len(self._ft_history) >= 3:
                dft = float(self._ft_history[-1] - self._ft_history[-3])
                dt = float(self._time_history[-1] - self._time_history[-3])
                if dt > 1e-6:
                    rate = abs(dft / dt)
                    result.force_rate = rate
                    result.force_rate_slip = (
                        rate > self.force_rate_thresh and fn > self.min_normal_force
                    )

        # ---------- 2) Marker 位移速度 ----------
        if marker_2d is not None:
            m = np.asarray(marker_2d, dtype=float)
            if m.ndim == 3 and m.shape[-1] == 2:
                if self._prev_marker is not None and self._prev_marker.shape == m.shape:
                    diff = m - self._prev_marker
                    vel = np.linalg.norm(diff, axis=-1)  # (H, W)
                    result.marker_mean_vel = float(np.mean(vel))
                    result.marker_max_vel = float(np.max(vel))
                    result.marker_vel_slip = result.marker_mean_vel > self.marker_vel_thresh
                    result.marker_vel_field = diff
                self._prev_marker = m.copy()

        # ---------- 3) 融合判定 ----------
        result.is_slip = (
            result.force_ratio_slip
            or result.marker_vel_slip
            or result.force_rate_slip
        )

        # ---------- 4) 标定期间收集样本 ----------
        if self._calibrating:
            self._calib_ratios.append(result.force_ratio)
            self._calib_marker_vels.append(result.marker_mean_vel)
            self._calib_force_rates.append(result.force_rate)
            self._calib_fns.append(result.fn)

        return result


# ==================== 可视化工具 ====================


def draw_slip_overlay(
    img: np.ndarray,
    result: SlipResult,
    label: str = "",
    show_marker_field: bool = True,
    detector: Optional[SlipDetector] = None,
) -> np.ndarray:
    """
    在图像上叠加滑动检测可视化信息。

    Parameters
    ----------
    img : BGR 图像
    result : SlipResult
    label : 传感器标签，如 "A" / "B"
    show_marker_field : 是否绘制 marker 速度向量场
    detector : 如果传入，额外显示标定状态和阈值
    """
    canvas = img.copy()
    h, w = canvas.shape[:2]
    font = cv2.FONT_HERSHEY_DUPLEX

    # 整体状态指示条
    if detector is not None and detector.is_calibrating:
        status_color = (0, 140, 255)
        status_text = f"CALIBRATING ({detector.calib_progress})"
    elif result.is_slip:
        status_color = (0, 0, 255)
        status_text = "SLIP!"
    else:
        status_color = (0, 200, 0)
        status_text = "STABLE"
    cv2.rectangle(canvas, (0, 0), (w, 26), status_color, -1)
    cv2.putText(
        canvas, f"{label} {status_text}", (5, 18),
        font, 0.45, (255, 255, 255), 1, cv2.LINE_AA,
    )

    # 各指标数值 + 当前阈值
    y0 = 44
    line_h = 16
    thr_r = detector.friction_coeff if detector else "?"
    thr_m = detector.marker_vel_thresh if detector else "?"
    thr_f = detector.force_rate_thresh if detector else "?"

    info_lines = [
        (f"Ft/Fn: {result.force_ratio:.3f} (thr={thr_r:.3f})" if isinstance(thr_r, float)
         else f"Ft/Fn: {result.force_ratio:.3f}",
         (0, 0, 255) if result.force_ratio_slip else (0, 255, 255)),
        (f"MarkerV: {result.marker_mean_vel:.3f} (thr={thr_m:.3f})" if isinstance(thr_m, float)
         else f"MarkerV: {result.marker_mean_vel:.3f}",
         (0, 0, 255) if result.marker_vel_slip else (0, 255, 255)),
        (f"dFt/dt: {result.force_rate:.3f} (thr={thr_f:.3f})" if isinstance(thr_f, float)
         else f"dFt/dt: {result.force_rate:.3f}",
         (0, 0, 255) if result.force_rate_slip else (0, 255, 255)),
        (f"Ft={result.ft:.3f}  Fn={result.fn:.3f}", (200, 200, 200)),
    ]

    if detector is not None and detector.is_calibrated:
        cr = detector.calibration
        info_lines.append(
            (f"[{cr.hardness_label}] k={cr.stiffness:.4f} N/mm", (255, 200, 100))
        )

    for i, (text, color) in enumerate(info_lines):
        cv2.putText(canvas, text, (5, y0 + i * line_h), font, 0.35, color, 1, cv2.LINE_AA)

    # Marker 速度向量场
    if show_marker_field and result.marker_vel_field is not None:
        vf = result.marker_vel_field  # (rows, cols, 2)
        vf_rows, vf_cols = vf.shape[:2]
        cell_h = h / vf_rows
        cell_w = w / vf_cols
        scale = 15.0
        high_vel_px = scale * 0.3
        for r in range(vf_rows):
            for c in range(vf_cols):
                cx = int((c + 0.5) * cell_w)
                cy = int((r + 0.5) * cell_h)
                dx = float(vf[r, c, 0]) * scale
                dy = float(vf[r, c, 1]) * scale
                mag = np.hypot(dx, dy)
                if mag < 0.5:
                    continue
                ex = int(cx + dx)
                ey = int(cy + dy)
                arrow_color = (0, 0, 255) if mag > high_vel_px else (0, 255, 0)
                cv2.arrowedLine(canvas, (cx, cy), (ex, ey), arrow_color, 1, tipLength=0.3)

    return canvas


def draw_slip_dashboard(
    result_a: SlipResult,
    result_b: Optional[SlipResult],
    width: int = 400,
    height: int = 200,
    detector_a: Optional[SlipDetector] = None,
    detector_b: Optional[SlipDetector] = None,
) -> np.ndarray:
    """绘制一个汇总仪表板图像，显示双传感器滑动检测概览 + 标定状态。"""
    dash = np.zeros((height, width, 3), dtype=np.uint8)
    font = cv2.FONT_HERSHEY_DUPLEX

    cv2.putText(dash, "Slip Detection Dashboard", (10, 22), font, 0.45, (255, 255, 255), 1, cv2.LINE_AA)

    half_w = width // 2
    for idx, (label, res, det) in enumerate([("A", result_a, detector_a), ("B", result_b, detector_b)]):
        x0 = idx * half_w
        y = 50

        if res is None:
            cv2.putText(dash, f"Sensor {label}: N/A", (x0 + 10, y), font, 0.4, (100, 100, 100), 1, cv2.LINE_AA)
            continue

        if det is not None and det.is_calibrating:
            color = (0, 140, 255)
            status = f"CALIB({det.calib_progress})"
        elif res.is_slip:
            color = (0, 0, 255)
            status = "SLIP"
        else:
            color = (0, 200, 0)
            status = "OK"

        cv2.putText(dash, f"Sensor {label}: {status}", (x0 + 10, y), font, 0.4, color, 1, cv2.LINE_AA)

        cv2.putText(
            dash, f"Ft/Fn={res.force_ratio:.3f}  mV={res.marker_mean_vel:.3f}  dFt={res.force_rate:.2f}",
            (x0 + 10, y + 18), font, 0.3, (180, 180, 180), 1, cv2.LINE_AA,
        )

        extra = ""
        if det is not None and det.is_calibrated:
            extra = f"  [{det.calibration.hardness_label}]"
        cv2.putText(
            dash, f"Ft={res.ft:.3f}N  Fn={res.fn:.3f}N{extra}",
            (x0 + 10, y + 34), font, 0.3, (150, 150, 150), 1, cv2.LINE_AA,
        )

        bar_x = x0 + 10
        bar_y = y + 42
        bar_w = half_w - 30
        bar_h = 8
        thr = det.friction_coeff if det else 0.8
        ratio_fill = min(res.force_ratio / max(thr, 0.01), 1.0)
        cv2.rectangle(dash, (bar_x, bar_y), (bar_x + bar_w, bar_y + bar_h), (80, 80, 80), -1)
        fill_color = (0, 0, 255) if res.force_ratio_slip else (0, 180, 0)
        cv2.rectangle(dash, (bar_x, bar_y), (bar_x + int(bar_w * ratio_fill), bar_y + bar_h), fill_color, -1)

    # 中间分隔线
    cv2.line(dash, (half_w, 30), (half_w, height - 5), (80, 80, 80), 1)

    return dash


# ==================== 独立运行 ====================

# 传感器配置
SENSOR_A_SERIAL = "OG000709"
SENSOR_B_SERIAL = "OG000716"
SENSOR_A_IP: Optional[str] = "192.168.66.2"
SENSOR_B_IP: Optional[str] = "192.168.66.2"


def _safe_read(sensor: Sensor):
    """安全地从传感器读取 ForceResultant + Marker2D + Rectify。"""
    try:
        src, force_res, marker_2d = sensor.selectSensorInfo(
            Sensor.OutputType.Rectify,
            Sensor.OutputType.ForceResultant,
            Sensor.OutputType.Marker2D,
        )
        return src, force_res, marker_2d
    except Exception:
        return None, None, None


def _make_row(imgs):
    """将一组图像统一高度后横向拼接。"""
    if not imgs:
        return None
    h = max(im.shape[0] for im in imgs)
    aligned = []
    for im in imgs:
        if im.shape[0] != h:
            scale = h / im.shape[0]
            im = cv2.resize(im, (int(im.shape[1] * scale), h))
        if im.ndim == 2:
            im = cv2.cvtColor(im, cv2.COLOR_GRAY2BGR)
        aligned.append(im)
    return np.hstack(aligned)


CALIB_DURATION = 3.0   # s，自动标定采集时长
CALIB_FN_MIN = 0.03    # N，开始标定需要的最低法向力（确认已接触）


def run_slip_detection_standalone():
    """
    独立运行模式：连接双传感器，实时显示滑动检测结果。

    流程：
    1. 启动后先自由显示（等待用户将物体放到传感器上）
    2. 检测到法向力 > CALIB_FN_MIN 时自动开始标定
    3. 标定完成后自动切换到检测模式，阈值已自适应
    4. 按 q 退出
    """
    print(f"连接传感器 A: {SENSOR_A_SERIAL} ...")
    sensor_a = Sensor.create(SENSOR_A_SERIAL, ip_address=SENSOR_A_IP)

    sensor_b: Optional[Sensor] = None
    try:
        if SENSOR_B_SERIAL:
            print(f"连接传感器 B: {SENSOR_B_SERIAL} ...")
            sensor_b = Sensor.create(SENSOR_B_SERIAL, ip_address=SENSOR_B_IP)
            print("传感器 B 连接成功。")
    except Exception as e:
        print(f"[WARN] 传感器 B 连接失败: {e}")

    det_a = SlipDetector()
    det_b = SlipDetector()

    # 日志
    log_time: List[float] = []
    log_ratio_a: List[float] = []
    log_ratio_b: List[float] = []
    log_mvel_a: List[float] = []
    log_mvel_b: List[float] = []
    log_slip_a: List[bool] = []
    log_slip_b: List[bool] = []

    calib_started = False
    calib_start_time = 0.0
    calib_done = False
    stiff_est = StiffnessEstimator()

    t0 = time.time()
    print("开始实时滑动检测（接触物体后自动标定），按 q 退出 ...")

    try:
        while True:
            now = time.time()

            # Sensor A
            src_a, fr_a, mk_a = _safe_read(sensor_a)
            res_a = det_a.update(fr_a, mk_a, now)

            # Sensor B
            res_b = None
            src_b = None
            if sensor_b is not None:
                src_b, fr_b, mk_b = _safe_read(sensor_b)
                res_b = det_b.update(fr_b, mk_b, now)

            # --- 自动标定逻辑 ---
            if not calib_started and not calib_done:
                if res_a.fn > CALIB_FN_MIN:
                    print(f"\n[CALIB] 检测到接触 (Fn={res_a.fn:.3f}N)，开始标定 {CALIB_DURATION}s ...")
                    det_a.start_calibration()
                    det_b.start_calibration()
                    calib_started = True
                    calib_start_time = now

            if calib_started and not calib_done:
                if now - calib_start_time >= CALIB_DURATION:
                    cr_a = det_a.finish_calibration(stiffness=stiff_est.estimate())
                    cr_b = det_b.finish_calibration(stiffness=stiff_est.estimate())
                    calib_done = True
                    print(f"\n[CALIB] === 传感器 A 标定结果 ===")
                    print(cr_a.summary())
                    if cr_b.calibrated:
                        print(f"\n[CALIB] === 传感器 B 标定结果 ===")
                        print(cr_b.summary())
                    print()

            # 构建显示
            rows = []

            if src_a is not None:
                vis_a = draw_slip_overlay(src_a, res_a, label="A",
                                          show_marker_field=True, detector=det_a)
                rows.append(vis_a)

            if src_b is not None and res_b is not None:
                vis_b = draw_slip_overlay(src_b, res_b, label="B",
                                          show_marker_field=True, detector=det_b)
                if rows:
                    if vis_b.shape[1] != rows[0].shape[1]:
                        vis_b = cv2.resize(vis_b, (rows[0].shape[1], vis_b.shape[0]))
                rows.append(vis_b)

            target_w = rows[0].shape[1] if rows else 400
            dash = draw_slip_dashboard(res_a, res_b, width=target_w, height=200,
                                       detector_a=det_a, detector_b=det_b)

            if rows:
                sensor_canvas = np.vstack(rows) if len(rows) > 1 else rows[0]
                if dash.shape[1] != sensor_canvas.shape[1]:
                    dash = cv2.resize(dash, (sensor_canvas.shape[1], dash.shape[0]))
                canvas = np.vstack([sensor_canvas, dash])
                cv2.imshow("Slip Detection", canvas)
            else:
                cv2.imshow("Slip Detection", dash)

            # 终端输出
            slip_str_a = "SLIP" if res_a.is_slip else "ok  "
            mode_str = "CALIB" if calib_started and not calib_done else ("AUTO" if calib_done else "WAIT")
            ratio_str = f"[{mode_str}] A: {slip_str_a} Ft/Fn={res_a.force_ratio:.3f} mVel={res_a.marker_mean_vel:.3f}"
            if res_b is not None:
                slip_str_b = "SLIP" if res_b.is_slip else "ok  "
                ratio_str += f"  |  B: {slip_str_b} Ft/Fn={res_b.force_ratio:.3f} mVel={res_b.marker_mean_vel:.3f}"
            print(f"\r{ratio_str}", end="", flush=True)

            # 记录
            log_time.append(now - t0)
            log_ratio_a.append(res_a.force_ratio)
            log_mvel_a.append(res_a.marker_mean_vel)
            log_slip_a.append(res_a.is_slip)
            log_ratio_b.append(res_b.force_ratio if res_b else 0.0)
            log_mvel_b.append(res_b.marker_mean_vel if res_b else 0.0)
            log_slip_b.append(res_b.is_slip if res_b else False)

            key = cv2.waitKey(30) & 0xFF
            if key == ord("q"):
                break

    except KeyboardInterrupt:
        print("\n检测到 Ctrl+C，退出 ...")

    cv2.destroyAllWindows()

    # 保存日志
    _save_slip_log(log_time, log_ratio_a, log_ratio_b, log_mvel_a, log_mvel_b, log_slip_a, log_slip_b)

    sensor_a.release()
    if sensor_b is not None:
        sensor_b.release()
    print("\n资源已释放。")


def _save_slip_log(
    t: List[float],
    ratio_a: List[float], ratio_b: List[float],
    mvel_a: List[float], mvel_b: List[float],
    slip_a: List[bool], slip_b: List[bool],
):
    """保存滑动检测日志为 CSV 和 PNG。"""
    if not t:
        return

    csv_path = "slip_detection_log.csv"
    try:
        with open(csv_path, "w") as f:
            f.write("time_s,ratio_a,ratio_b,marker_vel_a,marker_vel_b,slip_a,slip_b\n")
            for i in range(len(t)):
                f.write(
                    f"{t[i]:.4f},{ratio_a[i]:.4f},{ratio_b[i]:.4f},"
                    f"{mvel_a[i]:.4f},{mvel_b[i]:.4f},"
                    f"{int(slip_a[i])},{int(slip_b[i])}\n"
                )
        print(f"\n[LOG] 已保存日志到 {csv_path}")
    except Exception as e:
        print(f"[WARN] 保存日志失败: {e}")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)

        axes[0].plot(t, ratio_a, label="Ft/Fn A")
        axes[0].plot(t, ratio_b, label="Ft/Fn B", alpha=0.7)
        axes[0].set_ylabel("Force Ratio")
        axes[0].legend()
        axes[0].grid(True)

        axes[1].plot(t, mvel_a, label="Marker Vel A")
        axes[1].plot(t, mvel_b, label="Marker Vel B", alpha=0.7)
        axes[1].set_ylabel("Marker Velocity")
        axes[1].legend()
        axes[1].grid(True)

        slip_a_int = [int(s) for s in slip_a]
        slip_b_int = [int(s) for s in slip_b]
        axes[2].fill_between(t, slip_a_int, alpha=0.4, label="Slip A", color="red")
        axes[2].fill_between(t, slip_b_int, alpha=0.4, label="Slip B", color="blue")
        axes[2].set_ylabel("Slip Detected")
        axes[2].set_xlabel("Time (s)")
        axes[2].legend()
        axes[2].grid(True)

        plt.tight_layout()
        png_path = "slip_detection_plot.png"
        fig.savefig(png_path, dpi=150)
        plt.close(fig)
        print(f"[LOG] 已保存曲线到 {png_path}")
    except Exception as e:
        print(f"[WARN] 保存曲线失败: {e}")


if __name__ == "__main__":
    run_slip_detection_standalone()
