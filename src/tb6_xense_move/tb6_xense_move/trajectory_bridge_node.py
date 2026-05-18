import random
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32, Int32MultiArray
from std_srvs.srv import Trigger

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
    "{Var --type=wobj --name=wobj_700 --value={0,0,-0.7,0,0,0,1}}",
    "{SetWobj --wobj_var=wobj_700}",
]

ARM_JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
JOINTTARGET_SIZE = 10


class TrajectoryBridgeNode(Node):
    def __init__(self):
        super().__init__('trajectory_bridge_node')

        self.declare_parameter('robot_ip', '192.168.50.1')
        self.declare_parameter('robot_port', 5868)
        self.declare_parameter('rpc_timeout_ms', 30000)
        self.declare_parameter('auto_init', True)
        # 每点后等待(秒)。>0 时机械臂有更多时间执行每步，但总时长会超过轨迹时间，需配合 moveit 的 allowed_execution_duration_scaling
        self.declare_parameter('motion_complete_delay_s', 0.0)
        self.declare_parameter('dep_err', -0.02)

        robot_ip = self.get_parameter('robot_ip').value
        robot_port = self.get_parameter('robot_port').value
        self.rpc_timeout_ms = self.get_parameter('rpc_timeout_ms').value
        auto_init = self.get_parameter('auto_init').value
        self.motion_complete_delay_s = self.get_parameter('motion_complete_delay_s').value
        self.dep_err = self.get_parameter('dep_err').value

        self.get_logger().info(f'Connecting to True robot at {robot_ip}:{robot_port} ...')
        self.rpc_client = rpc.CPPClient(robot_ip, robot_port)
        self.get_logger().info('RPC client connected.')

        self.rpc_lock = threading.Lock()

        if auto_init:
            self._send_init_commands()

        self.latest_joint_positions = [0.0] * 6
        # 记录/还原：保存最近一次“记录”的关节角，用于 restore
        self.saved_joint_positions = None  # list of 6 floats or None

        # 与 robot_state_broadcaster 一致，否则收不到 joint_states（QoS RELIABILITY 不匹配）
        self.joint_sub = self.create_subscription(
            JointState, 'joint_states', self._joint_state_cb, qos_profile_sensor_data)

        cb_group = ReentrantCallbackGroup()
        self._record_srv = self.create_service(
            Trigger, 'record_joint_positions', self._record_cb, callback_group=cb_group)
        self._restore_srv = self.create_service(
            Trigger, 'restore_joint_positions', self._restore_cb, callback_group=cb_group)
        self._scan_table_srv = self.create_service(
            Trigger, 'move_to_scan_table', self._scan_table_cb, callback_group=cb_group)
        self.get_logger().info('Services: record_joint_positions, restore_joint_positions, move_to_scan_table.')

        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            'tb6_arm_controller/follow_joint_trajectory',
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=cb_group,
        )
        self.get_logger().info('FollowJointTrajectory action server ready.')

        self._latest_goal_pose = None
        self._latest_approach_depth = 0.0
        self._rt_counter = 0
        self._sub_goal_pose = self.create_subscription(
            PoseStamped, 'goal_pose', self._goal_pose_cb, 2)
        self._sub_approach_depth = self.create_subscription(
            Float32, 'grasp_approach_depth', self._approach_depth_cb, 2)
        self._movel_srv = self.create_service(
            Trigger, 'execute_movel', self._execute_movel_cb, callback_group=cb_group)
        self.get_logger().info('Service: execute_movel (MoveL to latest /goal_pose with approach).')

        # jog_cartesian 话题：Int32MultiArray [moving_type, direction, increase_count, coordinate]
        self._sub_jog = self.create_subscription(
            Int32MultiArray, 'jog_cartesian', self._jog_cartesian_cb, 10,
            callback_group=cb_group)
        self.get_logger().info('Topic: jog_cartesian [moving_type, direction, increase_count, coordinate]')

    def _joint_state_cb(self, msg: JointState):
        for i, name in enumerate(ARM_JOINT_NAMES):
            if name in msg.name:
                idx = msg.name.index(name)
                if idx < len(msg.position):
                    self.latest_joint_positions[i] = msg.position[idx]

    def _record_cb(self, request, response):
        del request
        with self.rpc_lock:
            self.saved_joint_positions = list(self.latest_joint_positions)
        self.get_logger().info(f'Recorded positions: {[f"{x:.4f}" for x in self.saved_joint_positions]}')
        response.success = True
        response.message = 'recorded'
        return response

    def _restore_cb(self, request, response):
        del request
        if self.saved_joint_positions is None:
            response.success = False
            response.message = 'no saved positions (call record_joint_positions first)'
            return response
        joint_values = list(self.saved_joint_positions) + [0.0] * (JOINTTARGET_SIZE - 6)
        var_name = 'restore_jt'
        values_str = ','.join(f'{v:.6f}' for v in joint_values)
        var_cmd = f'{{Var --type=jointtarget --name={var_name} --value={{{values_str}}}}}'
        move_cmd = f'{{MoveAbsJ --jointtarget_var={var_name}}}'
        ok1 = self._send_rpc_cmd(var_cmd)
        ok2 = self._send_rpc_cmd(move_cmd)
        if ok1 and ok2:
            response.success = True
            response.message = 'restore sent'
        else:
            response.success = False
            response.message = 'RPC failed'
        return response

    def _scan_table_cb(self, request, response):
        del request
        var_name = 'scan_table'
        values_str = '-0.034,-1.381,1.1,-1.289,-1.567,-0.019,0,0,0,0'
        var_cmd = f'{{Var --type=jointtarget --name={var_name} --value={{{values_str}}}}}'
        move_cmd = f'{{MoveAbsJ --jointtarget_var={var_name} --speed=v40}}'
        
        self.get_logger().info(f'[move_to_scan_table] RPC: {var_cmd}')
        self.get_logger().info(f'[move_to_scan_table] RPC: {move_cmd}')
        
        ok1 = self._send_rpc_cmd(var_cmd)
        ok2 = self._send_rpc_cmd(move_cmd)
        if ok1 and ok2:
            response.success = True
            response.message = '已发送移动到扫描桌面指令'
        else:
            response.success = False
            response.message = 'RPC failed'
        return response

    def _jog_cartesian_cb(self, msg: Int32MultiArray):
        """接收 jog_cartesian 话题并转发 JogCartesian RPC 指令。
        data: [moving_type, direction, increase_count, coordinate]
        """
        if len(msg.data) < 4:
            return
        moving_type, direction, increase_count, coordinate = msg.data[:4]
        speed_val = msg.data[4] if len(msg.data) > 4 else 25
        cmd = (
            f'{{JogCartesian --moving_type={moving_type}'
            f' --direction={direction}'
            f' --speed=v{speed_val}'
            f' --coordinate={coordinate}'
            f' --increase_count={increase_count}}}'
        )
        with self.rpc_lock:
            m = rpc.Msg(cmd)
            m.setMsgID(10001)
            m.setMsgSeqID(random.randint(1, 10000))
            res = self.rpc_client.CallAwait(m, self.rpc_timeout_ms)
            # CallAwait 返回的是 (status, msg) 元组
            if isinstance(res, tuple):
                status, msg_obj = res
                if status != 0:
                    self.get_logger().error(f'JogCartesian failed: status={status}')
            else:
                if res.getStatus() != 0:
                    self.get_logger().error(f'JogCartesian failed: status={res.getStatus()}, msg={res.getMsg()}')

    def _goal_pose_cb(self, msg: PoseStamped):
        self._latest_goal_pose = msg

    def _approach_depth_cb(self, msg: Float32):
        self._latest_approach_depth = float(msg.data)

    def _execute_movel_cb(self, request, response):
        """两步 MoveL：先到预抓取点 (z + depth)，再下降到抓取点 (goal_pose)。"""
        del request
        if self._latest_goal_pose is None:
            response.success = False
            response.message = '未收到 /goal_pose，请先调用 /run_grasp'
            return response

        goal = self._latest_goal_pose
        p = goal.pose.position
        q = goal.pose.orientation
        depth = self._latest_approach_depth

        self._rt_counter += 1
        pre_name = f'TCP_pre{self._rt_counter}'
        grasp_name = f'TCP_g{self._rt_counter}'

        # --- Step 1: 预抓取点 (goal_pose.z + depth) ---
        # 注意：因为机械臂是在世界坐标系下运动，向上的方向是 +Z
        # 所以预抓取点（在物体上方）的 Z 坐标应该是 抓取点 Z + depth
        pre_z = p.z + depth
        pre_values = [p.x, p.y, pre_z, q.x, q.y, q.z, q.w]
        pre_str = ','.join(f'{v:.6f}' for v in pre_values)
        pre_var = f'{{Var --type=robottarget --name={pre_name} --value={{{pre_str}}}}}'
        pre_move = f'{{MoveL --robottarget_var={pre_name} --speed=v30}}'

        self.get_logger().info(
            f'[execute_movel] Step 1/2 预抓取: '
            f'pos=({p.x:.4f},{p.y:.4f},{pre_z:.4f}) depth={depth:.4f}')
        self.get_logger().info(f'[execute_movel] RPC: {pre_var}')
        self.get_logger().info(f'[execute_movel] RPC: {pre_move}')

        ok = self._send_rpc_cmd(pre_var)
        if not ok:
            response.success = False
            response.message = f'RPC Var {pre_name} 设置失败'
            return response
        ok = self._send_rpc_cmd(pre_move)
        if not ok:
            response.success = False
            response.message = f'RPC MoveL {pre_name} 失败'
            return response

        # --- Step 2: 抓取点 (goal_pose.z + dep_err) ---
        grasp_z = p.z + self.dep_err
        grasp_values = [p.x, p.y, grasp_z, q.x, q.y, q.z, q.w]
        grasp_str = ','.join(f'{v:.6f}' for v in grasp_values)
        grasp_var = f'{{Var --type=robottarget --name={grasp_name} --value={{{grasp_str}}}}}'
        grasp_move = f'{{MoveL --robottarget_var={grasp_name} --speed=v30}}'

        self.get_logger().info(
            f'[execute_movel] Step 2/2 抓取: '
            f'pos=({p.x:.4f},{p.y:.4f},{grasp_z:.4f}) dep_err={self.dep_err:.4f}')
        self.get_logger().info(f'[execute_movel] RPC: {grasp_var}')
        self.get_logger().info(f'[execute_movel] RPC: {grasp_move}')

        ok = self._send_rpc_cmd(grasp_var)
        if not ok:
            response.success = False
            response.message = f'RPC Var {grasp_name} 设置失败'
            return response
        ok = self._send_rpc_cmd(grasp_move)
        if not ok:
            response.success = False
            response.message = f'RPC MoveL {grasp_name} 失败'
            return response

        response.success = True
        response.message = (
            f'MoveL 完成: 预抓取({p.x:.4f},{p.y:.4f},{pre_z:.4f}) '
            f'→ 抓取({p.x:.4f},{p.y:.4f},{grasp_z:.4f})')
        self._latest_goal_pose = None
        self._latest_approach_depth = 0.0
        return response

    def _goal_cb(self, goal_request):
        self.get_logger().info('Received trajectory goal.')
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle):
        self.get_logger().info('Received cancel request, sending Stop.')
        self._send_rpc_cmd('{Stop}')
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle):
        trajectory = goal_handle.request.trajectory
        joint_names = list(trajectory.joint_names)
        points = trajectory.points

        self.get_logger().info(
            f'Executing trajectory: {len(points)} points, '
            f'joints: {joint_names}')

        name_to_idx = {}
        for i, name in enumerate(ARM_JOINT_NAMES):
            if name in joint_names:
                name_to_idx[name] = joint_names.index(name)

        if not name_to_idx:
            self.get_logger().error('No matching joint names in trajectory.')
            goal_handle.abort()
            return FollowJointTrajectory.Result()

        feedback = FollowJointTrajectory.Feedback()
        feedback.joint_names = ARM_JOINT_NAMES

        t_start = time.monotonic()

        for i, point in enumerate(points):
            if goal_handle.is_cancel_requested:
                self.get_logger().info('Goal cancelled during execution.')
                goal_handle.canceled()
                return FollowJointTrajectory.Result()

            joint_values = [0.0] * JOINTTARGET_SIZE
            for j, arm_name in enumerate(ARM_JOINT_NAMES):
                if arm_name in name_to_idx:
                    traj_idx = name_to_idx[arm_name]
                    if traj_idx < len(point.positions):
                        joint_values[j] = point.positions[traj_idx]

            target_time = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
            elapsed = time.monotonic() - t_start
            wait = target_time - elapsed
            if wait > 0 and i > 0:
                time.sleep(wait)

            # 每个点用独立变量名，避免 MoveAbsJ 非阻塞时下一句覆盖 jt 导致只执行最后一点
            var_name = f'jt_{i}'
            values_str = ','.join(f'{v:.6f}' for v in joint_values)
            var_cmd = f'{{Var --type=jointtarget --name={var_name} --value={{{values_str}}}}}'
            move_cmd = f'{{MoveAbsJ --jointtarget_var={var_name}}}'

            ok1 = self._send_rpc_cmd(var_cmd)
            ok2 = self._send_rpc_cmd(move_cmd)

            if not (ok1 and ok2):
                self.get_logger().error(f'RPC failed at trajectory point {i}.')
                goal_handle.abort()
                return FollowJointTrajectory.Result()

            # 给机械臂时间执行当前点（RPC MoveAbsJ 通常非阻塞）
            if self.motion_complete_delay_s > 0:
                time.sleep(self.motion_complete_delay_s)

            feedback.actual.positions = list(self.latest_joint_positions)
            feedback.desired.positions = list(joint_values[:6])
            error = [
                feedback.actual.positions[k] - feedback.desired.positions[k]
                for k in range(6)
            ]
            feedback.error.positions = error
            goal_handle.publish_feedback(feedback)

            self.get_logger().info(
                f'  Point {i+1}/{len(points)} sent '
                f'(t={target_time:.2f}s)')

        self.get_logger().info('Trajectory execution complete.')
        goal_handle.succeed()
        result = FollowJointTrajectory.Result()
        return result

    def _send_init_commands(self):
        self.get_logger().info('Sending initialization commands...')
        for cmd in INIT_CMDS:
            ok = self._send_rpc_cmd(cmd)
            if not ok:
                self.get_logger().warn(f'Init command may have failed: {cmd}')
            time.sleep(0.1)
        self.get_logger().info('Initialization commands sent.')

    def _send_rpc_cmd(self, cmd: str) -> bool:
        with self.rpc_lock:
            try:
                msg = rpc.Msg(cmd)
                msg.setMsgID(10001)
                msg.setMsgSeqID(random.randint(1, 10000))
                res = self.rpc_client.CallAwait(msg, self.rpc_timeout_ms)
                
                # 兼容不同版本的 CallAwait 返回值
                if isinstance(res, tuple):
                    status, resp_list = res
                    if status == 0:
                        for r in resp_list:
                            self.get_logger().info(
                                f'RPC OK: {cmd} → code={r.code}, msg={r.message}')
                        return True
                    else:
                        details = '; '.join(
                            f'code={r.code}, msg={r.message}' for r in resp_list
                        ) if resp_list else 'no resp'
                        self.get_logger().warn(
                            f'RPC FAIL: {cmd}, status={status}, resp=[{details}]')
                        return False
                else:
                    if res.getStatus() == 0:
                        self.get_logger().info(f'RPC OK: {cmd}')
                        return True
                    else:
                        self.get_logger().warn(f'RPC FAIL: {cmd}, status={res.getStatus()}, msg={res.getMsg()}')
                        return False
            except Exception as e:
                self.get_logger().error(f'RPC exception: {e}')
                return False


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryBridgeNode()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
