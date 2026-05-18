"""
抓取执行节点：订阅 /goal_pose，提供 /execute_grasp 服务。

流程：打开夹爪 → 运动到预抓取位（z 抬高） → 运动到抓取位 → 关闭夹爪 → 抬起

Ctrl+C 时立即发送 SDK {Stop} 指令，防止机器人失控。

需要：
  - MoveIt2 move_group 已启动（提供 /compute_ik 服务）
  - trajectory_bridge_node 已启动（提供 FollowJointTrajectory action）
  - xense_gripper_node 已启动（提供 open/close 服务）
"""

import copy
import signal
import sys
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, RobotState
from builtin_interfaces.msg import Duration

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

_node_instance = None


def _send_sdk_stop():
    """直接通过 SDK RPC 发送 {Stop}，不依赖 ROS 节点状态。"""
    try:
        from tb6_xense_move import sdk_helper as sdk
        sdk.stop_motion(timeout_ms=2000)
        print('\033[31m[grasp_executor] SDK {Stop} 已发送，机器人停止\033[0m')
    except Exception as e:
        print('\033[31m[grasp_executor] SDK {Stop} 发送失败: %s\033[0m' % e)


def _signal_handler(signum, frame):
    """Ctrl+C / SIGINT / SIGTERM → 立即停止机器人。"""
    print('\n\033[31m[grasp_executor] 收到中断信号 (%s)，正在停止机器人...\033[0m' % signum)
    _send_sdk_stop()
    node = _node_instance
    if node is not None:
        node._interrupted = True
        try:
            node.get_logger().warn('收到中断信号，已发送 SDK {Stop}')
        except Exception:
            pass
    sys.exit(1)


class GraspExecutorNode(Node):
    def __init__(self):
        super().__init__('grasp_executor_node')

        self.declare_parameter('approach_offset_z', 0.10)
        self.declare_parameter('lift_offset_z', 0.10)
        self.declare_parameter('move_time_s', 4.0)
        self.declare_parameter('gripper_wait_s', 1.5)

        self._goal_pose = None
        self._current_joints = None
        self._executing = False
        self._interrupted = False
        self._current_goal_handle = None

        cb = ReentrantCallbackGroup()

        self.create_subscription(
            PoseStamped, 'goal_pose', self._cb_goal, 10, callback_group=cb)
        self.create_subscription(
            JointState, 'joint_states', self._cb_joints,
            qos_profile_sensor_data, callback_group=cb)

        self.create_service(
            Trigger, 'execute_grasp', self._cb_execute, callback_group=cb)
        self.create_service(
            Trigger, 'stop_robot', self._cb_stop, callback_group=cb)

        self._ik_client = self.create_client(
            GetPositionIK, '/compute_ik', callback_group=cb)
        self._traj_client = ActionClient(
            self, FollowJointTrajectory,
            'tb6_arm_controller/follow_joint_trajectory',
            callback_group=cb)
        self._gripper_open_client = self.create_client(
            Trigger, '/xense_gripper/open', callback_group=cb)
        self._gripper_close_client = self.create_client(
            Trigger, '/xense_gripper/close', callback_group=cb)

        self.get_logger().info(
            'grasp_executor_node 已启动。'
            '服务: /execute_grasp（执行抓取）, /stop_robot（紧急停止）。'
            'Ctrl+C 自动发送 SDK {Stop}')

    def _cb_goal(self, msg):
        self._goal_pose = msg
        gp = msg.pose.position
        self.get_logger().info(
            '收到 goal_pose: (%.4f, %.4f, %.4f) frame=%s'
            % (gp.x, gp.y, gp.z, msg.header.frame_id))

    def _cb_joints(self, msg):
        positions = [0.0] * 6
        for i, name in enumerate(ARM_JOINTS):
            if name in msg.name:
                idx = msg.name.index(name)
                if idx < len(msg.position):
                    positions[i] = msg.position[idx]
        self._current_joints = positions

    def _cb_stop(self, request, response):
        """紧急停止：发 SDK {Stop} 并取消当前轨迹。"""
        self._interrupted = True
        _send_sdk_stop()
        if self._current_goal_handle is not None:
            try:
                self._current_goal_handle.cancel_goal_async()
            except Exception:
                pass
        response.success = True
        response.message = '已发送 SDK {Stop}'
        return response

    def _cb_execute(self, request, response):
        if self._executing:
            response.success = False
            response.message = '正在执行中，请等待'
            return response
        if self._goal_pose is None:
            response.success = False
            response.message = '未收到 goal_pose，请先调用 /run_grasp'
            return response
        if self._current_joints is None:
            response.success = False
            response.message = '未收到 joint_states'
            return response

        self._executing = True
        self._interrupted = False
        try:
            result = self._execute_grasp_sequence()
            response.success = result[0]
            response.message = result[1]
        except Exception as e:
            self.get_logger().error('执行异常: %s' % e)
            _send_sdk_stop()
            response.success = False
            response.message = str(e)
        finally:
            self._executing = False
            self._current_goal_handle = None
        return response

    def _check_interrupted(self):
        if self._interrupted:
            self.get_logger().warn('抓取序列被中断')
            _send_sdk_stop()
            return True
        return False

    def _execute_grasp_sequence(self):
        goal = self._goal_pose
        approach_dz = self.get_parameter('approach_offset_z').value
        lift_dz = self.get_parameter('lift_offset_z').value
        gripper_wait = self.get_parameter('gripper_wait_s').value

        approach = copy.deepcopy(goal)
        approach.pose.position.z += approach_dz

        lift = copy.deepcopy(goal)
        lift.pose.position.z += lift_dz

        gp = goal.pose.position
        self.get_logger().info(
            '\033[33m[execute_grasp] 开始抓取序列:\n'
            '  目标: (%.4f, %.4f, %.4f)\n'
            '  预抓取: z+%.3fm  抬起: z+%.3fm\033[0m'
            % (gp.x, gp.y, gp.z, approach_dz, lift_dz))

        # ① 打开夹爪
        self.get_logger().info('[execute_grasp] ① 打开夹爪...')
        if not self._call_gripper(self._gripper_open_client):
            return (False, '打开夹爪失败')
        time.sleep(gripper_wait)
        if self._check_interrupted():
            return (False, '被中断')

        # ② 运动到预抓取位
        self.get_logger().info('[execute_grasp] ② 运动到预抓取位...')
        ok, msg = self._move_to_pose(approach)
        if not ok:
            return (False, '运动到预抓取位失败: ' + msg)
        if self._check_interrupted():
            return (False, '被中断')

        # ③ 运动到抓取位
        self.get_logger().info('[execute_grasp] ③ 运动到抓取位...')
        ok, msg = self._move_to_pose(goal)
        if not ok:
            return (False, '运动到抓取位失败: ' + msg)
        if self._check_interrupted():
            return (False, '被中断')

        # ④ 关闭夹爪
        self.get_logger().info('[execute_grasp] ④ 关闭夹爪...')
        if not self._call_gripper(self._gripper_close_client):
            return (False, '关闭夹爪失败')
        time.sleep(gripper_wait)
        if self._check_interrupted():
            return (False, '被中断')

        # ⑤ 抬起
        self.get_logger().info('[execute_grasp] ⑤ 抬起...')
        ok, msg = self._move_to_pose(lift)
        if not ok:
            return (False, '抬起失败: ' + msg)

        self.get_logger().info('\033[32m[execute_grasp] 抓取序列完成!\033[0m')
        return (True, '抓取完成: (%.4f, %.4f, %.4f)' % (gp.x, gp.y, gp.z))

    def _move_to_pose(self, pose_stamped):
        if self._check_interrupted():
            return (False, '被中断')

        joints = self._compute_ik(pose_stamped)
        if joints is None:
            return (False, 'IK 解算失败')

        self.get_logger().info(
            '  IK 结果: [%s]' % ', '.join('%.4f' % j for j in joints))

        ok = self._send_trajectory(joints)
        if not ok:
            return (False, 'FollowJointTrajectory 执行失败')
        return (True, 'ok')

    def _compute_ik(self, pose_stamped):
        if not self._ik_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('/compute_ik 服务不可用，MoveIt2 move_group 是否已启动？')
            return None

        req = GetPositionIK.Request()
        req.ik_request = PositionIKRequest()
        req.ik_request.group_name = 'tb6_arm'
        req.ik_request.robot_state = RobotState()
        req.ik_request.robot_state.joint_state.name = list(ARM_JOINTS)
        req.ik_request.robot_state.joint_state.position = list(self._current_joints)
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.timeout = Duration(sec=5)

        future = self._ik_client.call_async(req)
        start = time.monotonic()
        while not future.done():
            if self._interrupted:
                return None
            time.sleep(0.05)
            if time.monotonic() - start > 10.0:
                self.get_logger().error('IK 超时')
                return None

        result = future.result()
        if result is None or result.error_code.val != 1:
            code = result.error_code.val if result else 'None'
            self.get_logger().error('IK 失败，error_code=%s' % code)
            return None

        js = result.solution.joint_state
        joints = [0.0] * 6
        for i, name in enumerate(ARM_JOINTS):
            if name in js.name:
                idx = js.name.index(name)
                joints[i] = js.position[idx]
        return joints

    def _send_trajectory(self, target_joints):
        if not self._traj_client.wait_for_action_server(timeout_sec=5.0):
            self.get_logger().error(
                'FollowJointTrajectory action 不可用，trajectory_bridge_node 是否已启动？')
            return False

        move_time = self.get_parameter('move_time_s').value
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = list(ARM_JOINTS)

        point = JointTrajectoryPoint()
        point.positions = list(target_joints)
        point.time_from_start = Duration(
            sec=int(move_time), nanosec=int((move_time % 1) * 1e9))
        goal_msg.trajectory.points = [point]

        future = self._traj_client.send_goal_async(goal_msg)
        start = time.monotonic()
        while not future.done():
            if self._interrupted:
                return False
            time.sleep(0.05)
            if time.monotonic() - start > 10.0:
                self.get_logger().error('发送轨迹目标超时')
                return False

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('轨迹目标被拒绝')
            return False

        self._current_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        timeout = move_time + 15.0
        start = time.monotonic()
        while not result_future.done():
            if self._interrupted:
                try:
                    goal_handle.cancel_goal_async()
                except Exception:
                    pass
                _send_sdk_stop()
                return False
            time.sleep(0.1)
            if time.monotonic() - start > timeout:
                self.get_logger().error('轨迹执行超时')
                _send_sdk_stop()
                return False

        self._current_goal_handle = None
        self.get_logger().info('  轨迹执行完成')
        return True

    def _call_gripper(self, client):
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn('夹爪服务不可用，跳过')
            return True
        future = client.call_async(Trigger.Request())
        start = time.monotonic()
        while not future.done():
            if self._interrupted:
                return False
            time.sleep(0.05)
            if time.monotonic() - start > 10.0:
                self.get_logger().error('夹爪服务超时')
                return False
        result = future.result()
        if result and result.success:
            return True
        self.get_logger().warn('夹爪服务返回: %s' % (result.message if result else 'None'))
        return True


def main(args=None):
    global _node_instance
    rclpy.init(args=args)
    node = GraspExecutorNode()
    _node_instance = node

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, SystemExit):
        _send_sdk_stop()
    finally:
        _node_instance = None
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
