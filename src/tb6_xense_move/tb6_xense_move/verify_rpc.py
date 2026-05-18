import random
import time

from tb6_xense_sdk.true_rpc import rpc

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
    "{Var --type=jointtarget --name=j0 --value={0,0,0,0,0,0,0,0,0,0}}",
    "{Var --type=jointtarget --name=j1 --value={0.1,-1.5,0,0,0,0,0,0,0,0}}",
    "{Var --type=jointtarget --name=j2 --value={0.2,0,0,0,0,0,0,0,0,0}}",
    "{Var --type=jointtarget --name=j3 --value={-0.1,0,0,0,0,0,0,0,0,0}}",
    "{Var --type=jointtarget --name=j4 --value={-0.2,0,0,0,0,0,0,0,0,0}}"
]

MOTION_CMDS = [
    "{MoveAbsJ --jointtarget_var=j0}",
    "{MoveAbsJ --jointtarget_var=j1}"
]

MOTION_SPEEDL_CMDS = [
    "{SpeedL --vel={0.01,0,0,0,0,0} --last_count=1000}",
    "{SpeedL --vel={-0.01,0,0,0,0,0} --last_count=1000}",
    "{SpeedL --vel={0.01,0,0,0,0,0} --last_count=1000}",
    "{SpeedL --vel={-0.01,0,0,0,0,0} --last_count=1000}",
    "{Stop}",
    "{Start}",
]


def main():
    assert hasattr(rpc, 'CPPClient'), 'Missing CPPClient'
    assert hasattr(rpc, 'Msg'), 'Missing Msg'
    assert hasattr(rpc, 'CommResp'), 'Missing CommResp'

    msg = rpc.Msg('{Clear}')
    msg.setMsgID(1)
    msg.setMsgSeqID(1)

    print('[OK] rpc module loaded and API verified.')

    print("Connecting...")
    client = rpc.CPPClient("192.168.50.1", 5868)
    print("Connected!")

    send_rpcsy(client, INIT_CMDS, 500, 0.1)
    send_rpc_async(client, MOTION_SPEEDL_CMDS, 10000, 0.5)


def send_rpcsy(client, cmd_list, timeout_ms, sleep_time_s):
    for cmd in cmd_list:
        random_seq = random.randint(1, 10000)
        msg = rpc.Msg(cmd)
        msg.setMsgID(10001)
        msg.setMsgSeqID(random_seq)

        status, resp_list = client.CallAwait(msg, timeout_ms)

        if status == 0:
            print("*************Sync***************")
            print(f"model size: {len(resp_list)}")
            for r in resp_list:
                print(f"subcmd_index: {r.index}")
                print(f"return_code: {r.code}")
                print(f"return_message: {r.message}")
            print("********************************")
        else:
            print("!!!!!!!!!!!!!!!!!!Sync!!!!!!!!!!!!!!")
            print(f"Failed to execute command '{cmd}'. Status: {status}")
            print("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")

        time.sleep(sleep_time_s)


def send_rpc_async(client, cmd_list, timeout_ms, wait_time_s):
    def callback(status, resp_list):
        print("**************Async**************")
        if status < 0:
            print(f"Async request failed. Status: {status}, timeout!")
        else:
            print(f"model size: {len(resp_list)}")
            for r in resp_list:
                print(f"subcmd_index: {r.index}")
                print(f"return_code: {r.code}")
                print(f"return_message: {r.message}")
        print("*********************************")

    for cmd in cmd_list:
        random_seq = random.randint(1, 10000)
        msg = rpc.Msg(cmd)
        msg.setMsgID(10001)
        msg.setMsgSeqID(random_seq)

        success = client.CallAsync(msg, timeout_ms, callback)
        if not success:
            print(f"Failed to send async command: {cmd}")

        time.sleep(wait_time_s)

    print("All commands sent asynchronously")


if __name__ == '__main__':
    main()
