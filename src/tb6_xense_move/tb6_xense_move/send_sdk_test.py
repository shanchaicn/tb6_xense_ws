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
    # 世界坐标系 绕z轴旋转pi/2,四元数为(0,0,0.7071,0.7071)
    # Var --type=wobj --name=wobj0 --value={0,0,0,0,0,0,0.7071,0.7071}
    # SetWobj --wobj_var=wobj_new
    sdk.send_cmd("Var --type=wobj --name=wobj0 --value={0,0,0,0,0,0,0.7071,0.7071}")
    sdk.send_cmd("SetWobj --wobj_var=wobj0")
    # 4. 停止运动
    print("=== stop_motion ===")
    sdk.stop_motion()
    print("done.")


if __name__ == "__main__":
    main()