#!/usr/bin/env python3
"""
在 tb6_xense_move 下跑 MoveAbsJ 测试：先 init，再依次发 Var + MoveAbsJ，
用于确认 RPC 的 MoveAbsJ 是否可用（不依赖 ROS）。
用法: ros2 run tb6_xense_move run_moveabsj_test [--robot_ip IP] [--robot_port PORT]
"""
import argparse
import random
import time

from tb6_xense_sdk.true_rpc import rpc

# 与 trajectory_bridge_node 一致的初始化命令
INIT_CMDS = [
    "{Clear}",
    "{Disable}",
    "{Mode}",
    "{SetMaxToq}",
    "{Recover}",
    "{SetRate}",
    "{Enable}",
    "{Var --clear}",
    "{Recover}",
]

# 关节目标：10 个数 (6 臂 + 4 扩展)，单位与控制器一致（一般为弧度）
# 只跑两个点：零位 → 第二关节 -0.1 rad，执行完停在第二点（不再回零）
JOINT_TARGETS = [
    (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    (0.0, -0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
]


def send_rpc_sync(client, cmd: str, timeout_ms: int) -> bool:
    msg = rpc.Msg(cmd)
    msg.setMsgID(10001)
    msg.setMsgSeqID(random.randint(1, 10000))
    status, resp_list = client.CallAwait(msg, timeout_ms)
    if status == 0:
        return True
    print(f"  RPC failed: status={status}, cmd={cmd[:60]}...")
    return False


def main():
    parser = argparse.ArgumentParser(description="Test MoveAbsJ via RPC (no ROS).")
    parser.add_argument("--robot_ip", default="192.168.50.1", help="Robot RPC IP")
    parser.add_argument("--robot_port", type=int, default=5868, help="Robot RPC port")
    parser.add_argument("--timeout_ms", type=int, default=30000, help="RPC timeout ms")
    parser.add_argument("--hold_s", type=float, default=2.0, help="Seconds to hold between MoveAbsJ")
    args = parser.parse_args()

    assert hasattr(rpc, "CPPClient"), "Missing CPPClient"
    assert hasattr(rpc, "Msg"), "Missing Msg"

    print("[run_moveabsj_test] Connecting to {}:{} ...".format(args.robot_ip, args.robot_port))
    client = rpc.CPPClient(args.robot_ip, args.robot_port)
    print("[run_moveabsj_test] Connected.")

    print("[run_moveabsj_test] Sending init commands...")
    for cmd in INIT_CMDS:
        ok = send_rpc_sync(client, cmd, args.timeout_ms)
        if not ok:
            print("[run_moveabsj_test] WARN: init cmd may have failed:", cmd)
        time.sleep(0.1)
    print("[run_moveabsj_test] Init done.")

    print("[run_moveabsj_test] Testing MoveAbsJ ({} targets)...".format(len(JOINT_TARGETS)))
    for i, values in enumerate(JOINT_TARGETS):
        var_name = "jt_test_{}".format(i)
        values_str = ",".join("{:.6f}".format(v) for v in values)
        var_cmd = "{{Var --type=jointtarget --name={} --value={}{}{}}}".format(
            var_name, "{", values_str, "}"
        )
        move_cmd = "{{MoveAbsJ --jointtarget_var={}}}".format(var_name)

        ok_var = send_rpc_sync(client, var_cmd, args.timeout_ms)
        if not ok_var:
            print("[run_moveabsj_test] FAIL at target {}: Var failed.".format(i))
            return 1

        ok_move = send_rpc_sync(client, move_cmd, args.timeout_ms)
        if not ok_move:
            print("[run_moveabsj_test] FAIL at target {}: MoveAbsJ failed.".format(i))
            return 1

        print("[run_moveabsj_test]   Target {}/{} MoveAbsJ OK (hold {:.1f}s).".format(
            i + 1, len(JOINT_TARGETS), args.hold_s))
        time.sleep(args.hold_s)

    print("[run_moveabsj_test] All MoveAbsJ tests passed.")
    return 0


if __name__ == "__main__":
    exit(main())
