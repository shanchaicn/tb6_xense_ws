"""
传感器 OpenCV 实时显示模块。

提供：
- read_sensor_6d()    安全读取传感器 6D 力/力矩
- create_sensor()     按 SN + 可选 IP 创建传感器
- SensorDisplay       管理双传感器 OpenCV 实时画面 + 滑动检测的线程
"""

import os
import time
import threading
from typing import Optional

os.environ.pop("QT_XCB_GL_INTEGRATION", None)

import cv2
import numpy as np

from xensesdk import Sensor

try:
    from xense_gripper.slip_detection import SlipDetector, SlipResult, draw_slip_overlay, draw_slip_dashboard
except ImportError:
    SlipDetector = None  # type: ignore
    SlipResult = None    # type: ignore
    draw_slip_overlay = None
    draw_slip_dashboard = None


# ── 公共工具 ──────────────────────────────────────────────────────────

def create_sensor(serial: str, ip: Optional[str] = None) -> Optional[Sensor]:
    """按 SN 和可选 IP 创建传感器实例；失败返回 None。"""
    try:
        s = Sensor.create(serial, ip_address=ip) if ip else Sensor.create(serial)
        print(f"[OK] 传感器 {serial} 连接成功")
        return s
    except Exception as e:
        print(f"[WARN] 传感器 {serial} 连接失败: {e}")
        return None


def read_sensor_6d(sensor: Optional[Sensor]) -> np.ndarray:
    """安全读取传感器 ForceResultant，返回长度为 6 的数组 [Fx,Fy,Fz,Tx,Ty,Tz]。"""
    if sensor is None:
        return np.zeros(6)
    try:
        res = sensor.selectSensorInfo(Sensor.OutputType.ForceResultant)
        rf = np.asarray(res, dtype=float).flatten()
    except Exception:
        return np.zeros(6)
    if rf.shape[0] < 6:
        rf = np.pad(rf, (0, 6 - rf.shape[0]))
    return rf


# ── 内部渲染 ──────────────────────────────────────────────────────────

_FONT = cv2.FONT_HERSHEY_DUPLEX


def _grab_sensor_images(sensor: Sensor, label: str) -> list:
    """从传感器获取 Rectify / Difference / Depth + ForceResultant，
    返回带标注的 BGR 图像列表（3 张）。失败返回空列表。"""
    try:
        src, diff, depth, res_force = sensor.selectSensorInfo(
            Sensor.OutputType.Rectify,
            Sensor.OutputType.Difference,
            Sensor.OutputType.Depth,
            Sensor.OutputType.ForceResultant,
        )
    except Exception:
        return []
    if src is None:
        return []

    imgs: list = []

    # 1) Rectify + 力叠加
    rectify = src.copy()
    if res_force is not None:
        rf = np.asarray(res_force, dtype=float).flatten()
        if rf.shape[0] < 6:
            rf = np.pad(rf, (0, 6 - rf.shape[0]))
        cv2.putText(rectify, f"{label} Rectify  |F|={np.linalg.norm(rf[:3]):.2f}",
                     (5, 18), _FONT, 0.4, (0, 255, 0), 1, cv2.LINE_AA)
        cv2.putText(rectify, f"Fx={rf[0]:+.2f} Fy={rf[1]:+.2f} Fz={rf[2]:+.2f}",
                     (5, 36), _FONT, 0.35, (0, 255, 255), 1, cv2.LINE_AA)
    else:
        cv2.putText(rectify, f"{label} Rectify", (5, 18), _FONT, 0.4, (0, 255, 0), 1, cv2.LINE_AA)
    imgs.append(rectify)

    # 2) Difference
    diff_img = diff.copy() if diff is not None else np.zeros_like(src)
    cv2.putText(diff_img, f"{label} Difference", (5, 18), _FONT, 0.4, (0, 255, 0), 1, cv2.LINE_AA)
    imgs.append(diff_img)

    # 3) Depth → 伪彩色
    if depth is not None:
        d = np.asarray(depth, dtype=float)
        d_norm = cv2.normalize(d, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        depth_color = cv2.applyColorMap(d_norm, cv2.COLORMAP_JET)
        if depth_color.shape[:2] != src.shape[:2]:
            depth_color = cv2.resize(depth_color, (src.shape[1], src.shape[0]))
    else:
        depth_color = np.zeros_like(src)
    cv2.putText(depth_color, f"{label} Depth", (5, 18), _FONT, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
    imgs.append(depth_color)

    return imgs


def _make_row(imgs: list) -> Optional[np.ndarray]:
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


def _read_for_slip(sensor: Sensor):
    try:
        src, fr, mk = sensor.selectSensorInfo(
            Sensor.OutputType.Rectify,
            Sensor.OutputType.ForceResultant,
            Sensor.OutputType.Marker2D,
        )
        return src, fr, mk
    except Exception:
        return None, None, None


# ── SensorDisplay 类 ─────────────────────────────────────────────────

class SensorDisplay:
    """管理双传感器 OpenCV 实时显示线程（含可选滑动检测叠加）。

    用法::

        disp = SensorDisplay(sensor_a, sensor_b, slip_det_a=det_a, slip_det_b=det_b)
        disp.start()
        # ... 主循环 ...
        disp.stop()
    """

    def __init__(
        self,
        sensor_a: Sensor,
        sensor_b: Optional[Sensor] = None,
        *,
        slip_det_a: Optional["SlipDetector"] = None,
        slip_det_b: Optional["SlipDetector"] = None,
        window_name: str = "Sensor + Slip Detection",
    ):
        self.sensor_a = sensor_a
        self.sensor_b = sensor_b
        self.slip_det_a = slip_det_a
        self.slip_det_b = slip_det_b
        self.window_name = window_name

        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

    # ── 公开接口 ──

    def start(self):
        """启动显示线程。"""
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 2.0):
        """停止显示线程并关闭窗口。"""
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout)
        self._thread = None
        
        # 将销毁窗口移到 stop 中，确保在主线程或调用线程执行
        import cv2
        try:
            cv2.destroyWindow(self.window_name)
            for _ in range(5):
                cv2.waitKey(1)
        except Exception:
            pass

    @property
    def stopped(self) -> bool:
        """用户是否已按 q 关闭窗口。"""
        return self._stop_event.is_set()

    def wait_until_closed(self):
        """阻塞等待直到窗口被关闭（q 或 stop()）。"""
        try:
            while not self._stop_event.is_set():
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass

    # ── 内部循环 ──

    def _loop(self):
        import cv2
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        
        while not self._stop_event.is_set():
            rows: list = []
            now = time.time()

            # Sensor A: Rectify / Difference / Depth（+ Slip Overlay）横向一行
            imgs_a = _grab_sensor_images(self.sensor_a, "A")
            if not imgs_a:
                # 如果没抓到图像，创建一个黑色的占位图，防止窗口全黑不更新
                imgs_a = [np.zeros((480, 640, 3), dtype=np.uint8)]
                cv2.putText(imgs_a[0], "Sensor A: No Data", (50, 240), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
                
            res_a = SlipResult() if SlipResult is not None else None
            if self.slip_det_a is not None:
                src_a, fr_a, mk_a = _read_for_slip(self.sensor_a)
                res_a = self.slip_det_a.update(fr_a, mk_a, now)
                if src_a is not None and draw_slip_overlay is not None:
                    imgs_a.append(draw_slip_overlay(src_a, res_a, label="A", detector=self.slip_det_a))
            row_a = _make_row(imgs_a)
            if row_a is not None:
                rows.append(row_a)

            # Sensor B
            res_b = None
            if self.sensor_b is not None:
                imgs_b = _grab_sensor_images(self.sensor_b, "B")
                if not imgs_b:
                    imgs_b = [np.zeros((480, 640, 3), dtype=np.uint8)]
                    cv2.putText(imgs_b[0], "Sensor B: No Data", (50, 240), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
                    
                if self.slip_det_b is not None:
                    src_b, fr_b, mk_b = _read_for_slip(self.sensor_b)
                    res_b = self.slip_det_b.update(fr_b, mk_b, now)
                    if src_b is not None and draw_slip_overlay is not None:
                        imgs_b.append(draw_slip_overlay(src_b, res_b, label="B", detector=self.slip_det_b))
                row_b = _make_row(imgs_b)
                if row_b is not None:
                    if rows and row_b.shape[1] != rows[0].shape[1]:
                        row_b = cv2.resize(row_b, (rows[0].shape[1], row_b.shape[0]))
                    rows.append(row_b)

            # Dashboard
            if (self.slip_det_a is not None or self.slip_det_b is not None) \
                    and draw_slip_dashboard is not None:
                target_w = rows[0].shape[1] if rows else 600
                dash = draw_slip_dashboard(
                    res_a, res_b, width=target_w, height=100,
                    detector_a=self.slip_det_a, detector_b=self.slip_det_b,
                )
                if rows and dash.shape[1] != rows[0].shape[1]:
                    dash = cv2.resize(dash, (rows[0].shape[1], dash.shape[0]))
                rows.append(dash)

            if rows:
                canvas = np.vstack(rows)
                cv2.imshow(self.window_name, canvas)

            if cv2.waitKey(30) & 0xFF == ord("q"):
                self._stop_event.set()
                break
