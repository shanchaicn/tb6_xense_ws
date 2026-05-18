"""
tb6_xense_move.sdk_helper

在 Python 里方便发送 TB6 SDK 文本指令的简单封装。

依赖 tb6_xense_sdk.true_rpc，默认连接 192.168.50.1:5868。

典型用法：

    from tb6_xense_move import sdk_helper as sdk

    # 发送一条同步指令
    status, replies = sdk.send_sync("{Clear}")

    # 发送多条同步指令（带间隔）
    sdk.send_batch_sync([
        "{Clear}",
        "{Disable}",
        "{Mode}",
        "{SetMaxToq}",
        "{Recover}",
        "{SetRate}",
        "{Enable}",
    ], timeout_ms=5000, sleep_time_s=0.1)
"""

import os
import random
import time
from typing import List, Tuple

from tb6_xense_sdk.true_rpc import rpc

_DEFAULT_HOST = os.environ.get("TB6_RPC_HOST", "192.168.50.1")
_DEFAULT_PORT = int(os.environ.get("TB6_RPC_PORT", "5868"))

_client = None


def get_client():
    """获取全局 RPC Client（懒加载，自动连接一次，后续复用）。"""
    global _client
    if _client is None:
        _client = rpc.CPPClient(_DEFAULT_HOST, _DEFAULT_PORT)
    return _client


def _make_msg(cmd: str) -> "rpc.Msg":
    """构造一条带随机 SeqID 的 Msg。"""
    m = rpc.Msg(cmd)
    m.setMsgID(10001)
    m.setMsgSeqID(random.randint(1, 10000))
    return m


def send_sync(cmd: str, timeout_ms: int = 5000) -> Tuple[int, List["rpc.CommResp"]]:
    """
    发送一条同步 RPC 指令。

    :param cmd: 形如 "{Clear}"、"{MoveAbsJ --jointtarget_var=j0}" 的字符串
    :param timeout_ms: 超时时间（毫秒）
    :return: (status, resp_list)，status==0 表示成功
    """
    client = get_client()
    msg = _make_msg(cmd)
    status, resp_list = client.CallAwait(msg, timeout_ms)
    return status, list(resp_list or [])


def send_batch_sync(
    cmds: List[str],
    timeout_ms: int = 5000,
    sleep_time_s: float = 0.1,
) -> None:
    """
    依次同步发送多条指令，适合做初始化流程。

    :param cmds: 指令列表
    :param timeout_ms: 每条指令的超时时间（毫秒）
    :param sleep_time_s: 每条指令之间的等待时间（秒）
    """
    client = get_client()
    for cmd in cmds:
        msg = _make_msg(cmd)
        status, resp_list = client.CallAwait(msg, timeout_ms)
        if status != 0:
            print(f"[SDK][SYNC] 失败: {cmd}, status={status}")
        else:
            print(f"[SDK][SYNC] OK: {cmd}, replies={len(resp_list)}")
        time.sleep(sleep_time_s)


def send_async(
    cmds: List[str],
    timeout_ms: int = 5000,
    wait_time_s: float = 0.5,
) -> None:
    """
    异步发送多条指令，callback 里只打印结果。

    :param cmds: 指令列表
    :param timeout_ms: 每条指令的超时时间（毫秒）
    :param wait_time_s: 连续两次发送之间的等待时间（秒）
    """
    client = get_client()

    def _callback(status, resp_list):
        print("******** TB6 SDK ASYNC ********")
        if status < 0:
            print(f"Async request failed. status={status}, timeout!")
        else:
            print(f"model size: {len(resp_list)}")
            for r in resp_list:
                print(f"  index={r.index}, code={r.code}, msg={r.message}")
        print("********************************")

    for cmd in cmds:
        msg = _make_msg(cmd)
        ok = client.CallAsync(msg, timeout_ms, _callback)
        if not ok:
            print(f"[SDK][ASYNC] Failed to send: {cmd}")
        time.sleep(wait_time_s)


# -------- 通用构造：按“命令 + 参数”自动拼字符串 --------

def _format_value(v) -> str:
    """将 Python 值转成 SDK 文本参数."""
    # 列表 / 元组：转成 {a,b,c}
    if isinstance(v, (list, tuple)):
        inner = ",".join(f"{float(x):.6f}" if isinstance(x, (int, float)) else str(x) for x in v)
        return "{" + inner + "}"
    # 布尔：true/false
    if isinstance(v, bool):
        return "true" if v else "false"
    # 数字：保持浮点格式
    if isinstance(v, (int, float)):
        return f"{float(v):.6f}"
    # 其他：直接转字符串
    return str(v)


def build_cmd(name: str, **kwargs) -> str:
    """
    根据命令名 + 关键字参数构造一条 SDK 指令字符串。

    例如：
        build_cmd("MoveAbsJ", jointtarget_var="j0")
        -> "{MoveAbsJ --jointtarget_var=j0}"

        build_cmd("SpeedL", vel=[0.01,0,0,0,0,0], last_count=1000)
        -> "{SpeedL --vel={0.010000,0.000000,...} --last_count=1000.000000}"
    """
    parts = [name]
    for k, v in kwargs.items():
        parts.append(f"--{k}={_format_value(v)}")
    return "{" + " ".join(parts) + "}"


def send_cmd(name: str, timeout_ms: int = 5000, **kwargs) -> Tuple[int, List["rpc.CommResp"]]:
    """
    通用发送接口：给出命令名 + 参数即可。

    例如：
        send_cmd("MoveAbsJ", jointtarget_var="j0")
        send_cmd("SpeedL", vel=[0.01,0,0,0,0,0], last_count=1000)
    """
    cmd = build_cmd(name, **kwargs)
    return send_sync(cmd, timeout_ms=timeout_ms)


# -------- 高层封装：常用指令组合 --------

DEFAULT_INIT_CMDS = [
    "{Clear}",
    "{Disable}",
    "{Mode}",
    "{SetMaxToq}",
    "{Recover}",
    "{SetRate}",
    "{Enable}",
]


def init_robot(timeout_ms: int = 5000, sleep_time_s: float = 0.1) -> None:
    """执行一遍官方推荐的初始化流程（Clear/Mode/Enable 等）。"""
    send_batch_sync(DEFAULT_INIT_CMDS, timeout_ms=timeout_ms, sleep_time_s=sleep_time_s)


def move_absj(
    joints: List[float],
    name: str = "p1",
    timeout_ms: int = 10000,
) -> Tuple[int, List["rpc.CommResp"]]:
    """
    MoveAbsJ 的简单封装。

    :param joints: 关节角列表，长度 6 或 10（单位：弧度），不足 10 会在末尾补 0
    :param name: 在控制器里保存的 jointtarget 变量名
    """
    if len(joints) not in (6, 10):
        raise ValueError("joints 长度应为 6 或 10")
    vals = list(joints)
    while len(vals) < 10:
        vals.append(0.0)
    value_str = ",".join(f"{v:.6f}" for v in vals)
    cmd_var = f"{{Var --type=jointtarget --name={name} --value={{{{ {value_str} }}}}}}"
    cmd_move = f"{{MoveAbsJ --jointtarget_var={name}}}"
    # 先下发 Var，再 MoveAbsJ
    status, _ = send_sync(cmd_var, timeout_ms=timeout_ms)
    if status != 0:
        return status, []
    return send_sync(cmd_move, timeout_ms=timeout_ms)


def speed_l(
    vel: List[float],
    last_count: int = 1000,
    timeout_ms: int = 10000,
) -> Tuple[int, List["rpc.CommResp"]]:
    """
    SpeedL 直线速度控制的封装。

    :param vel: 6 维速度 [vx, vy, vz, wx, wy, wz]
    :param last_count: 持续周期计数
    """
    if len(vel) != 6:
        raise ValueError("vel 长度必须为 6: [vx,vy,vz,wx,wy,wz]")
    vel_str = ",".join(f"{v:.6f}" for v in vel)
    cmd = f"{{SpeedL --vel={{{{{ {vel_str} }}}}} --last_count={last_count}}}"
    return send_sync(cmd, timeout_ms=timeout_ms)


def stop_motion(timeout_ms: int = 5000) -> Tuple[int, List["rpc.CommResp"]]:
    """停止当前运动（对应 Stop 指令）。"""
    return send_sync("{Stop}", timeout_ms=timeout_ms)


def start_motion(timeout_ms: int = 5000) -> Tuple[int, List["rpc.CommResp"]]:
    """启动/恢复运动（对应 Start 指令）。"""
    return send_sync("{Start}", timeout_ms=timeout_ms)

