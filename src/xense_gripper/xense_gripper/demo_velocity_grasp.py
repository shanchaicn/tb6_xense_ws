"""
velocity_grasp_controller 使用示例。

运行::

    python3 demo_velocity_grasp.py

对比 demo_soft_grasp.py 的差异
------------------------------
- 无 SAFE 模式、无刚度/滑动标定
- 逼近阶段使用速度模式（set_speed），不发位置指令
- SafetyGuard 独立线程作最外环保护
- grasp() 阻塞至进入 hold → 此处模拟"机械臂运动" → release()
"""

import sys
import time
from typing import Optional

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from xense_gripper.velocity_grasp_controller import (
    VelocityGraspController,
    VelocityGraspConfig,
    GraspResult,
)


# ══════════════════════════════════════════════════════════════
#  根据实际硬件修改以下参数
# ══════════════════════════════════════════════════════════════

GRIPPER_MAC_ADDR  = "b6cb8bcf418c"

SENSOR_A_SERIAL   = "OG000709"
SENSOR_B_SERIAL   = "OG000716"
SENSOR_A_IP: Optional[str] = "192.168.66.2"
SENSOR_B_IP: Optional[str] = "192.168.66.2"

# 是否在单独窗口显示传感器图像（需要 OpenCV 显示环境）
SHOW_DISPLAY = False

# 抓取参数
CFG = VelocityGraspConfig(
    # ── 阶段一：速度逼近 ──
    approach_speed   = 20.0,   # mm/s，闭合速度
    approach_timeout = 15.0,   # s，超时中止
    f_contact        = 0.3,    # N，接触判据（仅 |Fz_A| + |Fz_B|）

    # ── 阶段二：精细闭合（位置控制小步步进）──
    fine_step        = 0.5,    # mm，每步步长
    fine_speed       = 5.0,    # mm/s，每步运动速度（set_position vmax）
    fine_settle_time = 0.15,   # s，每步后等力稳定的时间
    f_target         = 1.5,    # N，|Fz_A|+|Fz_B| 目标力
    fine_timeout     = 10.0,   # s

    # ── 阶段三：保持 ──
    hold_interval    = 0.05,   # s，保持循环周期
    f_hold_low       = 0.3,    # N，低于此值微步推进
    hold_advance_mm  = 0.5,    # mm，每次推进步长

    # ── 最外环安全限位（SafetyGuard 独立检查）──
    f_sensor_limit   = 8.0,    # N，传感器合力硬限位
    f_gripper_limit  = 25.0,   # N，夹爪力硬限位
    safety_rate      = 100.0,  # Hz
    overload_confirm_time = 0.1,  # s，超限持续该时间才触发松开

    # ── 夹爪基础 ──
    open_pos         = 80.0,   # mm
    min_pos          = 15.0,   # mm
    gripper_fmax     = 15.0,   # N
    open_speed       = 30.0,   # mm/s
    monitor_rate     = 50.0,   # Hz，力监测线程
)

# hold 阶段模拟"机械臂运动"时长（秒）；实际使用时替换为真实等待/通信
HOLD_DURATION = 5.0

# 是否保存调试图表
SAVE_DEBUG_PLOT = True
DEBUG_CSV  = "velocity_grasp_debug.csv"
DEBUG_PNG  = "velocity_grasp_debug.png"

# ══════════════════════════════════════════════════════════════


def _save_debug_plot(result: GraspResult, cfg: VelocityGraspConfig) -> None:
    """保存简要结果图（无详细时序日志，仅展示关键参数）。"""
    if not SAVE_DEBUG_PLOT:
        return
    try:
        fig, ax = plt.subplots(figsize=(7, 3))
        ax.axis("off")
        lines = [
            f"success       : {result.success}",
            f"hold_position : {result.hold_position:.2f} mm",
            f"contact_force : {result.contact_force:.3f} N   (|Fz_A|+|Fz_B| at hold)",
            f"error         : {result.error or '—'}",
            "",
            f"f_contact     : {cfg.f_contact} N",
            f"f_target      : {cfg.f_target} N",
            f"f_sensor_limit: {cfg.f_sensor_limit} N   (SafetyGuard)",
            f"f_gripper_lim : {cfg.f_gripper_limit} N   (SafetyGuard)",
            f"approach_speed: {cfg.approach_speed} mm/s",
            f"fine_speed    : {cfg.fine_speed} mm/s",
        ]
        ax.text(0.02, 0.98, "\n".join(lines),
                transform=ax.transAxes,
                va="top", ha="left",
                fontsize=9, family="monospace")
        ax.set_title("VelocityGraspController — Result Summary")
        plt.tight_layout()
        fig.savefig(DEBUG_PNG, dpi=120)
        plt.close(fig)
        print(f"[DEBUG] 结果图已保存到 {DEBUG_PNG}")
    except Exception as exc:
        print(f"[WARN] 保存调试图失败: {exc}", file=sys.stderr)


def run_velocity_grasp_demo():
    # ── 1. 创建控制器 ──────────────────────────────────────────
    ctrl = VelocityGraspController(
        gripper_mac    = GRIPPER_MAC_ADDR,
        sensor_a_serial= SENSOR_A_SERIAL,
        sensor_b_serial= SENSOR_B_SERIAL,
        sensor_a_ip    = SENSOR_A_IP,
        sensor_b_ip    = SENSOR_B_IP,
        config         = CFG,
        show_display   = SHOW_DISPLAY,
    )

    # ── 2. 连接传感器 + 夹爪 ───────────────────────────────────
    try:
        ctrl.connect()
    except RuntimeError as exc:
        print(f"[ERROR] 连接失败: {exc}")
        return

    result = GraspResult()
    try:
        # ── 3. 执行抓取（阻塞至 hold 或失败）─────────────────
        print("\n>>> 开始抓取 <<<")
        result = ctrl.grasp(timeout=30.0)

        if not result.success:
            print(f"\n[ERROR] 抓取失败: {result.error}")
            return

        print(
            f"\n[DEMO] 已进入 hold！"
            f"  位置={result.hold_position:.2f}mm"
            f"  接触力={result.contact_force:.3f}N"
        )

        # ── 4. hold 期间：模拟机械臂运动 ───────────────────────
        #    替换为实际的 move_arm_to(target_pose) 或等待 ROS action 完成
        print(f"[DEMO] 模拟机械臂运动 {HOLD_DURATION}s ...")
        t0 = time.time()
        while time.time() - t0 < HOLD_DURATION:
            if ctrl.is_emergency:
                print("\n[DEMO] SafetyGuard 触发了紧急停止，中断运动！")
                break
            fs = ctrl.force_state
            print(
                f"\r  hold pos={ctrl.hold_position:.2f}mm"
                f"  |Fz|={fs.sensor_force:.3f}N"
                f"  grip={fs.gripper_force:+.2f}N",
                end="", flush=True,
            )
            time.sleep(10)
        print()

        # ── 5. 松开 ────────────────────────────────────────────
        if not ctrl.is_emergency:
            ctrl.release()

    except KeyboardInterrupt:
        print("\n[DEMO] Ctrl+C，请求松开夹爪 ...")
        ctrl.release()

    finally:
        # ── 6. 释放所有资源 ────────────────────────────────────
        ctrl.close()

        # ── 7. 保存结果 ────────────────────────────────────────
        _save_debug_plot(result, CFG)

        print("\n[DEMO] 完成。")
        if SHOW_DISPLAY:
            ctrl.wait_display_closed()


def main():
    run_velocity_grasp_demo()


if __name__ == "__main__":
    main()
