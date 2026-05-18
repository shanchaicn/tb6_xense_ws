#!/usr/bin/env python3
"""
简单 TB6 SDK 测试脚本：
- 连接 192.168.50.1:5868
- 执行初始化指令
- 做一次 MoveAbsJ
"""

import time

from tb6_xense_move import sdk_helper as sdk  # 用的是你刚写好的模块


def main():
    # 1. 初始化机器人（Clear / Mode / Enable 等）
    print("=== init_robot ===")
    sdk.init_robot()

    # 2. MoveAbsJ 到一个测试姿态（自己改关节角）
    # 单位：弧度；6 个关节，不足 10 个会自动补 0
    target_joints = [0.0, -1.5, 1.5, 0.0, 1.2, 0.0]
    print("=== move_absj ===", target_joints)
    status, replies = sdk.move_absj(target_joints, name="TEST_J")
    print("status =", status)
    for r in replies:
        print(f"  index={r.index}, code={r.code}, msg={r.message}")

    # 3. 用 SpeedL 小幅度 TCP 直线移动（示例：X 正方向 1cm/s）
    print("=== speed_l forward ===")
    sdk.speed_l(vel=[0.01, 0.0, 0.0, 0.0, 0.0, 0.0], last_count=1000)
    time.sleep(1.0)
    print("=== speed_l backward ===")
    sdk.speed_l(vel=[-0.01, 0.0, 0.0, 0.0, 0.0, 0.0], last_count=1000)

    # 4. 停止运动
    print("=== stop_motion ===")
    sdk.stop_motion()
    print("done.")


if __name__ == "__main__":
    main()