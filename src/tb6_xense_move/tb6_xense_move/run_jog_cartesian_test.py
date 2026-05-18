#!/usr/bin/env python3
"""
JogCartesian 笛卡尔点动（姿态）测试脚本。

根据 SDK 手册 v1.7.4：
  moving_type: 0=X平动, 1=Y平动, 2=Z平动, 3=RX旋转, 4=RY旋转, 5=RZ旋转
  direction:   1=正方向, -1=负方向
  coordinate:  0=绝对世界坐标系, 1=工具坐标系
  speed:       速度变量名 (如 v100)
  increase_count: 控制周期数，决定运动持续时间

用法:
  # 交互键盘模式（默认）：按住按键持续点动，松开停止
  ros2 run tb6_xense_move run_jog_cartesian_test

  # 批量测试模式：依次跑指定轴
  ros2 run tb6_xense_move run_jog_cartesian_test --batch --axes 3 4 5
  ros2 run tb6_xense_move run_jog_cartesian_test --batch --increase_count 5000

键位说明 (交互模式):
  q/a : X+  / X-
  w/s : Y+  / Y-
  e/d : Z+  / Z-
  r/f : RX+ / RX-
  t/g : RY+ / RY-
  y/h : RZ+ / RZ-
  c   : 切换坐标系 (世界 <-> 工具)
  Esc/Ctrl+C : 退出
"""
import argparse
import sys
import termios
import threading
import time
import tty
import select

from tb6_xense_move import sdk_helper as sdk

AXIS_NAMES = {
    0: "X 平动",
    1: "Y 平动",
    2: "Z 平动",
    3: "RX 旋转",
    4: "RY 旋转",
    5: "RZ 旋转",
}

KEY_MAP = {
    'q': (0,  1), 'a': (0, -1),   # X
    'w': (1,  1), 's': (1, -1),   # Y
    'e': (2,  1), 'd': (2, -1),   # Z
    'r': (3,  1), 'f': (3, -1),   # RX
    't': (4,  1), 'g': (4, -1),   # RY
    'y': (5,  1), 'h': (5, -1),   # RZ
}


def build_jog_cartesian_cmd(
    moving_type: int,
    direction: int,
    speed: str = "v100",
    coordinate: int = 0,
    increase_count: int = 50,
) -> str:
    return (
        f"{{JogCartesian"
        f" --moving_type={moving_type}"
        f" --direction={direction}"
        f" --speed={speed}"
        f" --coordinate={coordinate}"
        f" --increase_count={increase_count}}}"
    )


# --------------- 交互键盘模式 ---------------

def _read_key(timeout=0.15):
    """非阻塞读取单个按键，超时返回 None。"""
    if select.select([sys.stdin], [], [], timeout)[0]:
        return sys.stdin.read(1)
    return None


def _print_keymap():
    print("┌─────────────────────────────────────────┐")
    print("│  按键    轴      方向                    │")
    print("│  q / a   X       +  /  -                 │")
    print("│  w / s   Y       +  /  -                 │")
    print("│  e / d   Z       +  /  -                 │")
    print("│  r / f   RX      +  /  -                 │")
    print("│  t / g   RY      +  /  -                 │")
    print("│  y / h   RZ      +  /  -                 │")
    print("│  c       切换坐标系 (世界 <-> 工具)      │")
    print("│  Esc     退出                            │")
    print("└─────────────────────────────────────────┘")


def run_interactive(speed: str, coordinate: int, increase_count: int, timeout_ms: int):
    """
    交互键盘模式：按住按键持续点动，松开停止。

    键盘读取与 RPC 发送分离到两个线程，消除 send_sync 阻塞导致的输入延迟。
    """
    coord = [coordinate]
    coord_names = {0: "世界坐标系", 1: "工具坐标系"}

    # 主线程写，发送线程读
    lock = threading.Lock()
    jog_request = {"axis": -1, "direction": 0, "active": False}
    running = [True]
    error_msg = [None]

    min_interval = 0.2

    def sender_loop():
        """后台线程：限频持续把 jog_request 里的请求发给机器人。"""
        prev_axis = -1
        prev_dir = 0
        was_active = False

        while running[0]:
            with lock:
                axis = jog_request["axis"]
                direction = jog_request["direction"]
                active = jog_request["active"]
                cur_coord = coord[0]

            if active:
                if not was_active or axis != prev_axis or direction != prev_dir:
                    label = AXIS_NAMES.get(axis, "?")
                    dir_label = "+" if direction == 1 else "-"
                    print(f"  ▶ {label} {dir_label}")
                    prev_axis = axis
                    prev_dir = direction

                t0 = time.time()
                cmd = build_jog_cartesian_cmd(
                    moving_type=axis,
                    direction=direction,
                    speed=speed,
                    coordinate=cur_coord,
                    increase_count=increase_count,
                )
                try:
                    status, _ = sdk.send_sync(cmd, timeout_ms=timeout_ms)
                    if status != 0:
                        error_msg[0] = f"RPC 返回错误 status={status}"
                        running[0] = False
                        return
                except Exception as e:
                    error_msg[0] = f"RPC 连接失败: {e}"
                    running[0] = False
                    return
                elapsed = time.time() - t0
                remaining = min_interval - elapsed
                if remaining > 0:
                    time.sleep(remaining)
                was_active = True
            else:
                if was_active:
                    print(f"  ■ 停止")
                    was_active = False
                    prev_axis = -1
                    prev_dir = 0
                time.sleep(0.02)

    print(f"\n=== 交互 JogCartesian 模式 ===")
    print(f"  速度: {speed}, increase_count: {increase_count}")
    print(f"  当前坐标系: {coord_names[coord[0]]}")

    print("  连接机器人...")
    try:
        sdk.get_client()
        status, _ = sdk.send_sync("{Recover}", timeout_ms=5000)
        if status != 0:
            print(f"  ✖ 连接测试失败 (status={status})，请检查机器人。")
            return
    except Exception as e:
        print(f"  ✖ 无法连接机器人: {e}")
        return
    print("  连接成功。")

    _print_keymap()
    print("按住对应按键即可点动，松开自动停止。\n")

    sender = threading.Thread(target=sender_loop, daemon=True)
    sender.start()

    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())

        last_key_time = 0.0

        while running[0]:
            key = _read_key(timeout=0.05)
            now = time.time()

            if error_msg[0] is not None:
                print(f"\n  ✖ {error_msg[0]}")
                print("  请检查机器人连接后重试。")
                break

            if key == '\x1b':  # Esc
                with lock:
                    jog_request["active"] = False
                print("\n退出交互模式。")
                break

            if key == 'c':
                with lock:
                    jog_request["active"] = False
                    coord[0] = 1 - coord[0]
                print(f"  >> 坐标系切换为: {coord_names[coord[0]]}")
                continue

            if key is not None and key in KEY_MAP:
                axis, direction = KEY_MAP[key]
                last_key_time = now
                with lock:
                    jog_request["axis"] = axis
                    jog_request["direction"] = direction
                    jog_request["active"] = True

            elif key is None and jog_request["active"]:
                if now - last_key_time > 0.15:
                    with lock:
                        jog_request["active"] = False

    except KeyboardInterrupt:
        with lock:
            jog_request["active"] = False
        print("\n退出交互模式。")
    finally:
        running[0] = False
        sender.join(timeout=2.0)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)


# --------------- 批量测试模式 ---------------

def jog_axis(
    axis: int,
    direction: int,
    speed: str,
    coordinate: int,
    increase_count: int,
    timeout_ms: int,
) -> bool:
    """对单个轴发送一次 JogCartesian 指令（同步阻塞直到运动完成）。"""
    label = AXIS_NAMES.get(axis, f"unknown({axis})")
    dir_label = "正方向(+)" if direction == 1 else "负方向(-)"
    print(f"\n--- JogCartesian: {label} {dir_label}, increase_count={increase_count} ---")

    cmd = build_jog_cartesian_cmd(
        moving_type=axis,
        direction=direction,
        speed=speed,
        coordinate=coordinate,
        increase_count=increase_count,
    )
    print(f"  CMD: {cmd}")

    t_start = time.time()
    status, _ = sdk.send_sync(cmd, timeout_ms=timeout_ms)
    elapsed = time.time() - t_start

    if status != 0:
        print(f"  FAIL: status={status}, 耗时 {elapsed:.2f}s")
        return False
    print(f"  OK, 耗时 {elapsed:.2f}s")
    return True


def run_batch(
    axes: list,
    direction: int,
    speed: str,
    coordinate: int,
    increase_count: int,
    pause_s: float,
    timeout_ms: int,
    both_dirs: bool,
):
    def _run_one_dir(d):
        for i, axis in enumerate(axes):
            ok = jog_axis(axis, d, speed, coordinate, increase_count, timeout_ms)
            if not ok:
                return False
            if i < len(axes) - 1 and pause_s > 0:
                print(f"  暂停 {pause_s:.1f}s 后继续下一个轴...")
                time.sleep(pause_s)
        return True

    if both_dirs:
        print("  模式: 双向 (先正后负)")
        for d in [1, -1]:
            if not _run_one_dir(d):
                return False
    else:
        if not _run_one_dir(direction):
            return False
    return True


# --------------- main ---------------

def main():
    parser = argparse.ArgumentParser(
        description="JogCartesian 笛卡尔点动测试 (不依赖 ROS Topic/Action)"
    )
    parser.add_argument(
        "--batch", action="store_true",
        help="批量测试模式 (非交互), 默认为交互键盘模式",
    )
    parser.add_argument(
        "--axes", type=int, nargs="+", default=[0, 1, 2, 3, 4, 5],
        help="[批量模式] 要测试的 moving_type 列表, 默认 0-5 全测",
    )
    parser.add_argument(
        "--direction", type=int, default=1, choices=[1, -1],
        help="[批量模式] 运动方向: 1=正方向, -1=负方向 (默认 1)",
    )
    parser.add_argument(
        "--both-dirs", action="store_true",
        help="[批量模式] 对每个轴先正方向再负方向各跑一次",
    )
    parser.add_argument(
        "--speed", default="v25",
        help="速度变量名 (默认 v25)",
    )
    parser.add_argument(
        "--coordinate", type=int, default=0, choices=[0, 1],
        help="参考坐标系: 0=世界坐标系, 1=工具坐标系 (默认 0)",
    )
    parser.add_argument(
        "--increase_count", type=int, default=50,
        help="控制周期数, 每次 Jog 的加速周期 (默认 50, 与示教器按钮一致)",
    )
    parser.add_argument(
        "--pause_s", type=float, default=1.0,
        help="[批量模式] 切换轴之间的暂停秒数 (默认 1.0)",
    )
    parser.add_argument(
        "--timeout_ms", type=int, default=30000,
        help="RPC 超时毫秒数 (默认 30000)",
    )
    parser.add_argument(
        "--skip-init", action="store_true",
        help="跳过机器人初始化 (如果已在其他脚本中完成)",
    )
    args = parser.parse_args()

    for axis in args.axes:
        if axis not in AXIS_NAMES:
            parser.error(f"无效的 moving_type: {axis}, 有效范围 0-5")

    if not args.skip_init:
        print("=== 初始化机器人 ===")
        sdk.init_robot(timeout_ms=args.timeout_ms)
        time.sleep(0.5)

    if args.batch:
        coord_label = "世界坐标系" if args.coordinate == 0 else "工具坐标系"
        print(f"\n=== JogCartesian 批量测试 ===")
        print(f"  坐标系: {coord_label}, 速度: {args.speed}, "
              f"increase_count: {args.increase_count}")
        ok = run_batch(
            axes=args.axes,
            direction=args.direction,
            speed=args.speed,
            coordinate=args.coordinate,
            increase_count=args.increase_count,
            pause_s=args.pause_s,
            timeout_ms=args.timeout_ms,
            both_dirs=args.both_dirs,
        )
        if not ok:
            print("\n=== 测试中断 ===")
            return 1
        print("\n=== JogCartesian 测试全部通过 ===")
    else:
        run_interactive(
            speed=args.speed,
            coordinate=args.coordinate,
            increase_count=args.increase_count,
            timeout_ms=args.timeout_ms,
        )

    return 0


if __name__ == "__main__":
    exit(main())
