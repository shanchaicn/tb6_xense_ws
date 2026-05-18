"""
速度模式柔性抓取控制器（无 SAFE 模式，无刚度/滑动标定）。

流程::

    ctrl = VelocityGraspController(
        gripper_mac="b6cb8bcf418c",
        sensor_a_serial="OG000709",
        sensor_b_serial="OG000716",
        sensor_a_ip="192.168.66.2",
        sensor_b_ip="192.168.66.2",
    )
    ctrl.connect()

    result = ctrl.grasp()          # 阻塞至抓稳（进入 hold），返回 GraspResult
    if result.success:
        move_arm_to(target_pose)   # hold 期间后台力监测持续运行
        ctrl.release()             # 触发松开

    ctrl.close()

三个阶段
---------
1. **速度逼近**：以 approach_speed mm/s 闭合，力监测线程实时读取
   ``|Fz_A| + |Fz_B|``，传感器合力超过 f_contact 阈值后立即停速。
2. **精细闭合**：以 fine_speed mm/s 慢速施压，直到传感器合力
   ``|Fz_A| + |Fz_B| >= f_target``，停速并锁定位置。
3. **保持**：维持当前位置；若传感器合力跌破 f_hold_low 则微步推进补偿；
   一直等到外部调用 release() 才松开。

多线程说明
----------
::

    ┌─ ForceMonitor (monitor_rate Hz) ─────────────────────────────────┐
    │  读夹爪力 + 传感器 Fz → 写 _fs（加锁）                           │
    └───────────────────────────────────────────────────────────────────┘
             │ 共享 _fs
    ┌─ SafetyGuard (safety_rate Hz) ────────────────────────────────────┐
    │  读 _fs 快照，独立检查 f_sensor_limit / f_gripper_limit           │
    │  超限 → 立即 _abort()，不依赖 Worker 当前状态                     │
    └───────────────────────────────────────────────────────────────────┘
             │ _emergency / _release_req
    ┌─ GraspWorker ─────────────────────────────────────────────────────┐
    │  三阶段状态机；每个内循环均检查 _emergency，可被 SafetyGuard       │
    │  随时打断；grasp() 阻塞等待 _grasp_done 事件                      │
    └───────────────────────────────────────────────────────────────────┘

安全层级
--------
- **最外环（SafetyGuard）**：完全独立于 Worker，以 safety_rate Hz 运行，
  监控 ``|Fz_A|+|Fz_B| >= f_sensor_limit`` 或 ``|gripper_force| >= f_gripper_limit``，
  任一超限连续保持 ``overload_confirm_time`` 后急停并张开夹爪。
- **内层（Worker 内循环）**：Worker 在逼近/精细/保持各阶段的轮询中同步
  检查同一限位，提供双重保险。
"""

from __future__ import annotations

import sys
import time
import threading
from dataclasses import dataclass
from typing import Optional

import numpy as np

from xensesdk import Sensor
from xensegripper import XenseGripper
from xense_gripper.sensor_display import SensorDisplay, create_sensor, read_sensor_6d


# ═════════════════════════════════════════════════════════════════
#  配置
# ═════════════════════════════════════════════════════════════════

@dataclass
class VelocityGraspConfig:
    """抓取参数，按物体和场景调整。"""

    # ── 阶段一：速度逼近 ──────────────────────────────────────
    approach_speed: float = 20.0     # mm/s，闭合速度（正值 = 合拢方向）
    approach_timeout: float = 15.0   # s，超时后中止
    f_contact: float = 0.3           # N，接触判据：传感器合力 = |Fz_A| + |Fz_B|

    # ── 阶段二：精细闭合（位置控制小步步进）─────────────────────
    fine_step: float = 0.5           # mm，每步步长（越小越精细）
    fine_speed: float = 5.0          # mm/s，每步运动速度（set_position vmax）
    fine_settle_time: float = 0.15   # s，每步后等待力稳定的时间
    f_target: float = 1.5            # N，传感器合力目标 |Fz_A|+|Fz_B|
    fine_timeout: float = 10.0       # s，阶段二整体超时

    # ── 阶段三：保持 ──────────────────────────────────────────
    hold_interval: float = 0.05      # s，保持循环周期
    f_hold_low: float = 0.3          # N，低于此值触发微步推进
    hold_advance_mm: float = 0.5     # mm，每次推进步长

    # ── 最外环安全限位（SafetyGuard 独立检查）──────────────────
    # 传感器合力：|Fz_A| + |Fz_B|
    f_sensor_limit: float = 8.0      # N，传感器 Fz 合力硬限位
    # 夹爪自身力：|gripper_force|（来自 get_gripper_status）
    f_gripper_limit: float = 25.0    # N，夹爪力硬限位
    # SafetyGuard 检查频率；直接读已有 _fs，不额外调用硬件
    safety_rate: float = 100.0       # Hz
    # 超限确认时间：必须连续超限该时长才触发急停（滤除瞬时尖峰）
    overload_confirm_time: float = 0.1  # s

    # ── 夹爪基础参数 ──────────────────────────────────────────
    open_pos: float = 80.0           # mm，完全打开位置
    min_pos: float = 15.0            # mm，最小闭合位置
    gripper_fmax: float = 15.0       # N，位置命令最大力
    open_speed: float = 30.0         # mm/s，打开速度

    # ── 力监测线程 ────────────────────────────────────────────
    monitor_rate: float = 50.0       # Hz


# ═════════════════════════════════════════════════════════════════
#  数据结构
# ═════════════════════════════════════════════════════════════════

@dataclass
class GraspResult:
    """grasp() 的返回值。"""
    success: bool = False
    hold_position: float = 0.0
    contact_force: float = 0.0       # 进入 hold 时的传感器合力
    error: str = ""


@dataclass
class _ForceState:
    """力监测线程与工作线程共享的快照（不对外暴露，通过属性访问副本）。"""
    gripper_force: float = 0.0
    fz_a: float = 0.0
    fz_b: float = 0.0
    position: float = 0.0
    timestamp: float = 0.0

    @property
    def sensor_force(self) -> float:
        """传感器合力：|Fz_A| + |Fz_B|"""
        return abs(self.fz_a) + abs(self.fz_b)

    @property
    def total_force(self) -> float:
        """总力：|gripper_f| + |Fz_A| + |Fz_B|"""
        return abs(self.gripper_force) + self.sensor_force


# ═════════════════════════════════════════════════════════════════
#  控制器
# ═════════════════════════════════════════════════════════════════

class VelocityGraspController:
    """速度逼近 + 多线程力监测 + 安全守卫 + 位置保持抓取控制器。

    线程模型
    --------
    - **ForceMonitor**：以 monitor_rate Hz 轮询夹爪状态 + 传感器 Fz，写入 ``_fs``。
    - **SafetyGuard**：以 safety_rate Hz 读 ``_fs`` 快照，独立检查安全限位，
      超限立即急停，不依赖 Worker 当前执行状态。
    - **GraspWorker**：三阶段状态机，每个内循环检查 ``_emergency``，
      可被 SafetyGuard 随时打断。
    """

    def __init__(
        self,
        gripper_mac: str,
        sensor_a_serial: str,
        sensor_b_serial: Optional[str] = None,
        sensor_a_ip: Optional[str] = None,
        sensor_b_ip: Optional[str] = None,
        config: Optional[VelocityGraspConfig] = None,
        show_display: bool = False,
    ):
        self._gripper_mac = gripper_mac
        self._sensor_a_serial = sensor_a_serial
        self._sensor_b_serial = sensor_b_serial
        self._sensor_a_ip = sensor_a_ip
        self._sensor_b_ip = sensor_b_ip
        self.cfg = config or VelocityGraspConfig()
        self._show_display = show_display

        self._gripper: Optional[XenseGripper] = None
        self._sensor_a: Optional[Sensor] = None
        self._sensor_b: Optional[Sensor] = None
        self._display: Optional[SensorDisplay] = None

        # ── 事件 ──
        self._stop_monitor = threading.Event()   # 停止 ForceMonitor + SafetyGuard
        self._release_req = threading.Event()    # 外部请求释放（也用于 _abort 解除 hold 阻塞）
        self._grasp_done = threading.Event()     # 阶段 1-2 完成，进入 hold
        self._worker_done = threading.Event()    # Worker 线程完全退出
        self._emergency = threading.Event()      # SafetyGuard / 内层 超限紧急停止

        # ── 共享状态 ──
        self._lock = threading.Lock()
        self._fs = _ForceState()
        self._hold_pos: float = 0.0
        self._grasp_result = GraspResult()
        self._sensor_over_start: float = 0.0
        self._gripper_over_start: float = 0.0

        # ── 线程句柄 ──
        self._monitor_thread: Optional[threading.Thread] = None
        self._safety_thread: Optional[threading.Thread] = None
        self._worker_thread: Optional[threading.Thread] = None

        self._connected = False

    # ── 公开属性 ──────────────────────────────────────────────

    @property
    def force_state(self) -> _ForceState:
        """返回当前力状态快照（线程安全副本）。"""
        with self._lock:
            return _ForceState(
                gripper_force=self._fs.gripper_force,
                fz_a=self._fs.fz_a,
                fz_b=self._fs.fz_b,
                position=self._fs.position,
                timestamp=self._fs.timestamp,
            )

    @property
    def is_holding(self) -> bool:
        """是否正在保持抓取。"""
        return self._grasp_done.is_set() and not self._release_req.is_set()

    @property
    def is_emergency(self) -> bool:
        """是否发生紧急停止。"""
        return self._emergency.is_set()

    @property
    def hold_position(self) -> float:
        """当前保持目标位置（mm）。"""
        with self._lock:
            return self._hold_pos

    # ── 连接 / 断开 ──────────────────────────────────────────

    def connect(self):
        """连接传感器 + 夹爪，打开夹爪到初始位置。"""
        if self._connected:
            return

        print(f"[CTRL] 连接传感器 A: {self._sensor_a_serial} ...")
        self._sensor_a = create_sensor(self._sensor_a_serial, self._sensor_a_ip)
        if self._sensor_a is None:
            raise RuntimeError(f"传感器 A ({self._sensor_a_serial}) 连接失败")

        if self._sensor_b_serial:
            print(f"[CTRL] 连接传感器 B: {self._sensor_b_serial} ...")
            self._sensor_b = create_sensor(self._sensor_b_serial, self._sensor_b_ip)

        if self._show_display:
            self._display = SensorDisplay(self._sensor_a, self._sensor_b)
            self._display.start()
            print("[CTRL] OpenCV 显示已启动。")

        print(f"[CTRL] 连接夹爪，MAC = {self._gripper_mac} ...")
        self._gripper = XenseGripper.create(mac_addr=self._gripper_mac)

        c = self.cfg
        self._gripper.set_position(c.open_pos, vmax=c.open_speed, fmax=c.gripper_fmax)
        time.sleep(1.0)
        print("[CTRL] 夹爪已连接并打开。")

        self._connected = True

    def close(self):
        """释放所有资源（停止线程、断开传感器/夹爪）。"""
        self._release_req.set()
        if self._worker_thread and self._worker_thread.is_alive():
            self._worker_thread.join(timeout=5.0)

        self._stop_monitor.set()   # 同时停止 ForceMonitor 和 SafetyGuard
        if self._monitor_thread and self._monitor_thread.is_alive():
            self._monitor_thread.join(timeout=2.0)
        if self._safety_thread and self._safety_thread.is_alive():
            self._safety_thread.join(timeout=2.0)

        if self._display:
            self._display.stop()
            self._display = None

        for sensor in (self._sensor_a, self._sensor_b):
            if sensor:
                try:
                    sensor.release()
                except Exception:
                    pass
        self._sensor_a = None
        self._sensor_b = None
        self._connected = False
        print("[CTRL] 资源已释放。")

    # ── 核心 API ─────────────────────────────────────────────

    def grasp(self, timeout: float = 30.0) -> GraspResult:
        """执行抓取。

        启动 ForceMonitor + GraspWorker 两个后台线程，阻塞直至进入
        hold 阶段或失败。成功后可自由移动机械臂，完成后调用 release()。

        Args:
            timeout: 等待进入 hold 的最大秒数。

        Returns:
            GraspResult（success=True 表示已进入 hold）。
        """
        if not self._connected:
            raise RuntimeError("未连接，请先调用 connect()")

        # 每次抓取前都先张开到 open_pos，避免上一次残留位置影响阶段一。
        self._prepare_open_for_grasp()

        self._stop_monitor.clear()
        self._release_req.clear()
        self._grasp_done.clear()
        self._worker_done.clear()
        self._emergency.clear()
        self._grasp_result = GraspResult()
        with self._lock:
            self._sensor_over_start = 0.0
            self._gripper_over_start = 0.0

        # 启动力监测线程
        self._monitor_thread = threading.Thread(
            target=self._force_monitor_loop,
            daemon=True,
            name="ForceMonitor",
        )
        self._monitor_thread.start()

        # 启动安全守卫线程（最外环）
        self._safety_thread = threading.Thread(
            target=self._safety_guard_loop,
            daemon=True,
            name="SafetyGuard",
        )
        self._safety_thread.start()

        # 启动工作线程
        self._worker_thread = threading.Thread(
            target=self._worker_loop,
            daemon=True,
            name="GraspWorker",
        )
        self._worker_thread.start()

        if not self._grasp_done.wait(timeout=timeout):
            self._release_req.set()
            self._worker_thread.join(timeout=5.0)
            self._stop_monitor.set()
            self._grasp_result.success = False
            self._grasp_result.error = "抓取超时"
            return self._grasp_result

        return self._grasp_result

    def _prepare_open_for_grasp(self):
        """抓取开始前将夹爪打开到 open_pos。"""
        c = self.cfg
        try:
            self._gripper.set_position(c.open_pos, vmax=c.open_speed, fmax=c.gripper_fmax)
            # 给硬件一点时间执行开启动作，避免阶段一从中间位置起步
            time.sleep(0.8)
        except Exception:
            # 不阻断流程；后续阶段仍有安全保护
            pass

    def release(self, timeout: float = 5.0):
        """松开夹爪，停止 hold 循环。阻塞至完成（或超时）。"""
        if not self._worker_thread or not self._worker_thread.is_alive():
            self._open_gripper()
            return

        print("[CTRL] 请求释放 ...")
        self._release_req.set()
        self._worker_done.wait(timeout=timeout)
        self._stop_monitor.set()   # 同时停止 ForceMonitor 和 SafetyGuard
        print("[CTRL] 已释放。")

    def wait_display_closed(self):
        """阻塞等待 OpenCV 窗口关闭（按 q）。"""
        if self._display:
            self._display.wait_until_closed()

    # ── 内部：力监测线程 ──────────────────────────────────────

    def _force_monitor_loop(self):
        """ForceMonitor 线程：以 monitor_rate Hz 持续读取状态，写入 _fs。"""
        interval = 1.0 / max(self.cfg.monitor_rate, 1.0)

        while not self._stop_monitor.is_set():
            try:
                status = self._gripper.get_gripper_status()
                if isinstance(status, dict):
                    gf = float(status.get("force", 0.0) or 0.0)
                    pos = float(status.get("position", 0.0) or 0.0)
                else:
                    gf, pos = 0.0, 0.0

                rf_a = read_sensor_6d(self._sensor_a)
                rf_b = read_sensor_6d(self._sensor_b)

                with self._lock:
                    self._fs.gripper_force = gf
                    self._fs.fz_a = float(rf_a[2])
                    self._fs.fz_b = float(rf_b[2])
                    self._fs.position = pos
                    self._fs.timestamp = time.time()

            except Exception:
                pass

            time.sleep(interval)

    def _read_fs(self) -> _ForceState:
        """取力状态快照（线程安全）。"""
        with self._lock:
            return _ForceState(
                gripper_force=self._fs.gripper_force,
                fz_a=self._fs.fz_a,
                fz_b=self._fs.fz_b,
                position=self._fs.position,
                timestamp=self._fs.timestamp,
            )

    # ── 内部：安全守卫线程（最外环）──────────────────────────

    def _safety_guard_loop(self):
        """SafetyGuard 线程：独立于 Worker，以 safety_rate Hz 检查安全限位。

        直接读取 ForceMonitor 已写入的 _fs 快照，零额外硬件调用。
        一旦 ``|Fz_A|+|Fz_B| >= f_sensor_limit``
        或  ``|gripper_force| >= f_gripper_limit`` 持续超过 overload_confirm_time，
        调用 _abort()。
        """
        c = self.cfg
        interval = 1.0 / max(c.safety_rate, 1.0)

        # 等待 ForceMonitor 完成第一帧
        time.sleep(0.05)

        while not self._stop_monitor.is_set():
            if not self._emergency.is_set():
                fs = self._read_fs()

                msg = self._check_overload_persist(fs, "安全")
                if msg is not None:
                    print(f"\n{msg}")
                    self._abort(msg)

            time.sleep(interval)

    # ── 内部：工作线程 ────────────────────────────────────────

    def _worker_loop(self):
        """GraspWorker 线程：速度逼近 → 精细闭合 → 保持 → 释放。"""
        c = self.cfg
        gripper = self._gripper

        try:
            # 等力监测线程积累到第一帧数据
            time.sleep(0.15)

            # ──────────────────────────────────────────────────
            # 阶段一：速度逼近
            # ──────────────────────────────────────────────────
            print(f"\n{'='*60}")
            print(f"  阶段一：速度逼近  speed={c.approach_speed} mm/s  "
                  f"接触阈值={c.f_contact} N")
            print(f"{'='*60}")

            gripper.enable_mode(XenseGripper.ControlMode.SPEED)
            gripper.set_speed(c.approach_speed)

            contact = False
            t0 = time.time()
            while (time.time() - t0 < c.approach_timeout
                   and not self._emergency.is_set()):
                fs = self._read_fs()

                print(
                    f"\r  pos:{fs.position:6.2f}mm  grip:{fs.gripper_force:+.2f}N  "
                    f"|Fz|:{fs.sensor_force:.3f}N  total:{fs.total_force:.3f}N",
                    end="", flush=True,
                )

                if self._is_overload(fs, "逼近"):
                    return

                if fs.sensor_force >= c.f_contact:
                    self._stop_speed(gripper)
                    hold_pos = fs.position
                    gripper.set_position(hold_pos, vmax=c.open_speed, fmax=c.gripper_fmax)
                    print(
                        f"\n[逼近] 接触！|Fz|={fs.sensor_force:.3f}N  "
                        f"停在 {hold_pos:.2f}mm"
                    )
                    contact = True
                    break

                time.sleep(1.0 / c.monitor_rate)

            if self._emergency.is_set():
                return

            if not contact:
                self._stop_speed(gripper)
                self._abort("逼近超时，未检测到接触")
                return

            time.sleep(0.2)

            # ──────────────────────────────────────────────────
            # 阶段二：精细闭合（位置控制小步步进）
            # ──────────────────────────────────────────────────
            print(f"\n{'='*60}")
            print(f"  阶段二：精细闭合（位置控制）"
                  f"  步长={c.fine_step}mm  速度={c.fine_speed}mm/s  "
                  f"目标={c.f_target}N")
            print(f"{'='*60}")

            # 从接触点当前位置开始
            fine_pos = self._read_fs().position
            fine_ok = False
            t1 = time.time()

            while (fine_pos > c.min_pos
                   and not self._emergency.is_set()
                   and time.time() - t1 < c.fine_timeout):

                # 发出下一个位置目标
                fine_pos = max(fine_pos - c.fine_step, c.min_pos)
                gripper.set_position(fine_pos, vmax=c.fine_speed, fmax=c.gripper_fmax)

                # 等待力稳定，期间持续检测
                t_settle = time.time()
                while (time.time() - t_settle < c.fine_settle_time
                       and not self._emergency.is_set()):
                    fs = self._read_fs()

                    print(
                        f"\r  pos:{fs.position:6.2f}mm → {fine_pos:.2f}mm  "
                        f"|Fz|:{fs.sensor_force:.3f}N  "
                        f"grip:{fs.gripper_force:+.2f}N",
                        end="", flush=True,
                    )

                    if self._is_overload(fs, "精细"):
                        return

                    if fs.sensor_force >= c.f_target:
                        hold_pos = fine_pos
                        print(
                            f"\n[精细] 目标力达到！|Fz|={fs.sensor_force:.3f}N  "
                            f"位置={hold_pos:.2f}mm"
                        )
                        fine_ok = True
                        break

                    time.sleep(1.0 / c.monitor_rate)

                if fine_ok or self._emergency.is_set():
                    break

            if self._emergency.is_set():
                return

            if not fine_ok:
                # 超时或已到 min_pos，以当前目标位置进入保持
                hold_pos = fine_pos
                fs = self._read_fs()
                print(
                    f"\n[精细] {'超时' if time.time() - t1 >= c.fine_timeout else '到达最小位置'}，"
                    f"以 {hold_pos:.2f}mm 进入保持  |Fz|={fs.sensor_force:.3f}N"
                )

            # ──────────────────────────────────────────────────
            # 阶段三：保持（等待 release_req）
            # ──────────────────────────────────────────────────
            fs = self._read_fs()
            with self._lock:
                self._hold_pos = hold_pos

            self._grasp_result.success = True
            self._grasp_result.hold_position = hold_pos
            self._grasp_result.contact_force = fs.sensor_force
            self._grasp_done.set()

            print(
                f"\n[CTRL] 抓取成功！保持位置={hold_pos:.2f}mm  "
                f"|Fz|={fs.sensor_force:.3f}N"
            )
            print("[CTRL] 等待 release() 命令 ...")

            while (not self._release_req.is_set()
                   and not self._emergency.is_set()):
                fs = self._read_fs()

                if self._is_overload(fs, "保持"):
                    return

                # 传感器力太低，微步推进补偿
                if fs.sensor_force < c.f_hold_low and hold_pos > c.min_pos:
                    hold_pos = max(hold_pos - c.hold_advance_mm, c.min_pos)
                    gripper.set_position(hold_pos, vmax=c.open_speed, fmax=c.gripper_fmax)
                    with self._lock:
                        self._hold_pos = hold_pos

                time.sleep(c.hold_interval)

            if self._emergency.is_set():
                return

            print("\n[CTRL] 松开夹爪 ...")
            self._open_gripper()

        except KeyboardInterrupt:
            print("\n[CTRL] Ctrl+C，中止并张开夹爪 ...")
            self._stop_speed(gripper)
            self._open_gripper()
        except Exception as exc:
            print(f"\n[CTRL] 未预期错误: {exc}", file=sys.stderr)
            self._stop_speed(gripper)
            self._open_gripper()
        finally:
            self._grasp_done.set()
            self._worker_done.set()

    # ── 内部工具 ──────────────────────────────────────────────

    def _stop_speed(self, gripper: XenseGripper):
        """安全停止速度模式。"""
        try:
            gripper.set_speed(0)
        except Exception:
            pass
        try:
            gripper.disable_mode()
        except Exception:
            pass

    def _open_gripper(self):
        """尝试打开夹爪（重试 3 次）。"""
        c = self.cfg
        for _ in range(3):
            try:
                self._gripper.set_position(c.open_pos, vmax=c.open_speed, fmax=c.gripper_fmax)
                time.sleep(1.5)
                return
            except Exception:
                time.sleep(0.5)

    def _is_overload(self, fs: _ForceState, phase: str) -> bool:
        """Worker 内层超限检查（与 SafetyGuard 同限位，形成双重保险）。

        Returns:
            True 表示已超限并触发 _abort，调用方应立即 return。
        """
        msg = self._check_overload_persist(fs, phase)
        if msg is not None:
            print(f"\n{msg}")
            self._abort(msg)
            return True
        return False

    def _check_overload_persist(self, fs: _ForceState, phase: str) -> Optional[str]:
        """超限延时确认。

        只有当超限连续保持 `overload_confirm_time` 秒，才返回告警文本。
        """
        c = self.cfg
        now = time.time()
        sensor_over = fs.sensor_force >= c.f_sensor_limit
        gripper_over = abs(fs.gripper_force) >= c.f_gripper_limit

        with self._lock:
            if sensor_over:
                if self._sensor_over_start <= 0.0:
                    self._sensor_over_start = now
            else:
                self._sensor_over_start = 0.0

            if gripper_over:
                if self._gripper_over_start <= 0.0:
                    self._gripper_over_start = now
            else:
                self._gripper_over_start = 0.0

            sensor_dt = now - self._sensor_over_start if sensor_over else 0.0
            gripper_dt = now - self._gripper_over_start if gripper_over else 0.0

        if sensor_over and sensor_dt >= c.overload_confirm_time:
            return (
                f"[{phase}] 传感器合力超限持续 {sensor_dt:.3f}s "
                f"(|Fz_A|={abs(fs.fz_a):.3f}N, |Fz_B|={abs(fs.fz_b):.3f}N, "
                f"合={fs.sensor_force:.3f}N >= {c.f_sensor_limit}N)"
            )

        if gripper_over and gripper_dt >= c.overload_confirm_time:
            return (
                f"[{phase}] 夹爪力超限持续 {gripper_dt:.3f}s "
                f"(gripper_force={fs.gripper_force:+.2f}N >= {c.f_gripper_limit}N)"
            )

        return None

    def _abort(self, reason: str):
        """紧急中止：设 emergency → 解除 Worker 所有阻塞 → 停速 → 打开夹爪。

        可由 SafetyGuard 或 Worker 内层任意线程调用，幂等（重复调用无副作用）。
        """
        if self._emergency.is_set():
            return   # 已经在处理，避免重入

        self._emergency.set()
        self._release_req.set()   # 解除 hold while 循环的阻塞

        self._grasp_result.success = False
        self._grasp_result.error = reason

        self._stop_speed(self._gripper)
        self._open_gripper()

        self._grasp_done.set()    # 解除 grasp() 的 wait，让调用方尽快感知
        self._worker_done.set()
        print(f"\n[CTRL] 紧急中止：{reason}")
