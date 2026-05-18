import threading
import time
from typing import List

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node

from control_msgs.action import GripperCommand
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from xense_gripper_interfaces.srv import (
    EnableMode,
    SetControlParam,
    SetLedColor,
    SetSpeed,
)
from xensegripper import XenseGripper


class XenseGripperNode(Node):
    def __init__(self) -> None:
        super().__init__("xense_gripper")

        # 参数
        self.declare_parameter("mac_addr", "b6cb8bcf418c")
        self.declare_parameter("default_speed", 80.0)  # mm/s
        self.declare_parameter("default_force", 27.0)  # N
        self.declare_parameter(
            "joint_names", ["xense_finger_left_joint", "xense_finger_right_joint"]
        )
        self.declare_parameter("state_publish_rate", 30)
        self.declare_parameter("feedback_publish_rate", 10)

        mac_addr = self.get_parameter("mac_addr").get_parameter_value().string_value
        if not mac_addr:
            self.get_logger().warn(
                "Parameter 'mac_addr' is empty, XenseGripper will not connect until set."
            )
            self._gripper = None
        else:
            self._gripper = XenseGripper.create(mac_addr=mac_addr)
            self.get_logger().info(f"Connected to XenseGripper with MAC {mac_addr}")

        self._default_speed = float(
            self.get_parameter("default_speed").get_parameter_value().double_value
        )
        self._default_force = float(
            self.get_parameter("default_force").get_parameter_value().double_value
        )
        self._joint_names: List[str] = list(
            self.get_parameter("joint_names").get_parameter_value().string_array_value
        )
        if len(self._joint_names) != 2:
            self.get_logger().warn("Parameter 'joint_names' should have length 2.")

        state_rate = int(
            self.get_parameter("state_publish_rate").get_parameter_value().integer_value
        )
        feedback_rate = int(
            self.get_parameter("feedback_publish_rate")
            .get_parameter_value()
            .integer_value
        )

        self._current_position_mm = 0.0  # 0~85mm
        self._max_width_mm = 85.0
        self._lock = threading.Lock()

        # --- 服务 ---
        # 停止/保持当前位置
        self._stop_srv = self.create_service(Trigger, "~/stop", self._on_stop)
        # 打开/关闭
        self._open_srv = self.create_service(Trigger, "~/open", self._on_open)
        self._close_srv = self.create_service(Trigger, "~/close", self._on_close)
        # 标定
        self._calibrate_srv = self.create_service(Trigger, "~/calibrate", self._on_calibrate)
        # 模式控制
        self._enable_mode_srv = self.create_service(
            EnableMode, "~/enable_mode", self._on_enable_mode
        )
        self._disable_mode_srv = self.create_service(
            Trigger, "~/disable_mode", self._on_disable_mode
        )
        # LED / 速度 / 控制参数 / 状态 查询/设置
        self._set_led_srv = self.create_service(
            SetLedColor, "~/set_led_color", self._on_set_led_color
        )
        self._set_speed_srv = self.create_service(
            SetSpeed, "~/set_speed", self._on_set_speed
        )
        self._set_ctrl_param_srv = self.create_service(
            SetControlParam, "~/set_control_param", self._on_set_control_param
        )
        self._get_ctrl_param_srv = self.create_service(
            Trigger, "~/get_control_param", self._on_get_control_param
        )
        self._get_status_srv = self.create_service(
            Trigger, "~/get_status", self._on_get_status
        )

        # --- 动作 ---
        self._gripper_action = ActionServer(
            self,
            GripperCommand,
            "~/gripper_action",
            execute_callback=self._execute_gripper_command,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
        )

        # --- 话题 ---
        self._js_pub = self.create_publisher(JointState, "~/joint_states", 1)
        self._status_pub = self.create_publisher(DiagnosticArray, "~/status", 1)

        self._state_timer = self.create_timer(
            1.0 / max(state_rate, 1), self._publish_state_and_status
        )
        self._feedback_period = 1.0 / max(feedback_rate, 1)

        # 后台线程：从 SDK 拉状态
        self._status_thread = threading.Thread(target=self._status_loop, daemon=True)
        self._status_thread.start()

    # --- 内部工具 ---
    def _status_loop(self) -> None:
        """后台线程：从 xensegripper 读取状态，更新当前位置等。"""
        while rclpy.ok():
            if self._gripper is not None:
                try:
                    status = self._gripper.get_gripper_status()
                    if isinstance(status, dict) and "position" in status:
                        with self._lock:
                            # SDK 文档中 position 单位是 mm
                            self._current_position_mm = float(status["position"])
                except Exception as e:  # noqa: BLE001
                    self.get_logger().error(f"get_gripper_status failed: {e}")
            time.sleep(0.05)

    # --- Service 回调 ---
    def _on_stop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:  # noqa: ARG002
        if self._gripper is None:
            response.success = False
            response.message = "Gripper not connected"
            return response
        try:
            with self._lock:
                pos = self._current_position_mm
            self._gripper.set_position(pos, self._default_speed, self._default_force)
            response.success = True
            response.message = "Commanded hold current position"
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to stop gripper: {e}"
        return response

    def _on_open(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:  # noqa: ARG002
        if self._gripper is None:
            response.success = False
            response.message = "Gripper not connected"
            return response
        try:
            if hasattr(self._gripper, "open_gripper"):
                self._gripper.open_gripper()
            else:
                # 退化实现：直接设定到最大开度
                self._gripper.set_position(85.0, self._default_speed, self._default_force)
            response.success = True
            response.message = "Opened"
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to open gripper: {e}"
        return response

    def _on_close(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:  # noqa: ARG002
        if self._gripper is None:
            response.success = False
            response.message = "Gripper not connected"
            return response
        try:
            if hasattr(self._gripper, "close_gripper"):
                self._gripper.close_gripper()
            else:
                self._gripper.set_position(0.0, self._default_speed, self._default_force)
            response.success = True
            response.message = "Closed"
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to close gripper: {e}"
        return response

    def _on_calibrate(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:  # noqa: ARG002
        if self._gripper is None:
            response.success = False
            response.message = "Gripper not connected"
            return response
        try:
            self._gripper.calibrate()
            response.success = True
            response.message = "Calibrated"
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to calibrate: {e}"
        return response

    def _on_enable_mode(self, request: EnableMode.Request, response: EnableMode.Response) -> EnableMode.Response:
        """启用控制模式，通过自定义 srv 字段传递模式和序列号。"""
        if self._gripper is None or not hasattr(self._gripper, "enable_mode"):
            response.success = False
            response.message = "Gripper not connected or enable_mode not available"
            return response
        try:
            mode_str = request.mode.strip().upper()
            serial = request.serial_number.strip() or None
            mode_map = {
                "POSITION": self._gripper.ControlMode.POSITION,
                "SPEED": self._gripper.ControlMode.SPEED,
                "SAFE": self._gripper.ControlMode.SAFE,
            }
            if mode_str not in mode_map:
                response.success = False
                response.message = f"Unknown mode '{mode_str}'"
                return response
            self._gripper.enable_mode(mode_map[mode_str], serial_number=serial)
            response.success = True
            response.message = f"Enabled mode {mode_str}"
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to enable mode: {e}"
        return response

    def _on_disable_mode(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:  # noqa: ARG002
        if self._gripper is None or not hasattr(self._gripper, "disable_mode"):
            response.success = False
            response.message = "Gripper not connected or disable_mode not available"
            return response
        try:
            self._gripper.disable_mode()
            response.success = True
            response.message = "Mode disabled"
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to disable mode: {e}"
        return response

    def _on_set_led_color(self, request: SetLedColor.Request, response: SetLedColor.Response) -> SetLedColor.Response:
        """设置 LED 颜色，通过 r/g/b 字段。"""
        if self._gripper is None or not hasattr(self._gripper, "set_led_color"):
            response.success = False
            response.message = "Gripper not connected or set_led_color not available"
            return response
        try:
            r = int(request.r)
            g = int(request.g)
            b = int(request.b)
            self._gripper.set_led_color(r, g, b)
            response.success = True
            response.message = f"LED set to ({r},{g},{b})"
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to set LED color: {e}"
        return response

    def _on_set_speed(self, request: SetSpeed.Request, response: SetSpeed.Response) -> SetSpeed.Response:
        """设置速度，单位 mm/s。"""
        if self._gripper is None or not hasattr(self._gripper, "set_speed"):
            response.success = False
            response.message = "Gripper not connected or set_speed not available"
            return response
        try:
            speed = float(request.speed)
            self._gripper.set_speed(speed)
            self._default_speed = speed
            response.success = True
            response.message = f"Speed set to {speed} mm/s"
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to set speed: {e}"
        return response

    def _on_set_control_param(self, request: SetControlParam.Request, response: SetControlParam.Response) -> SetControlParam.Response:
        """设置 SAFE 控制参数，直接使用 srv 字段。"""
        if self._gripper is None or not hasattr(self._gripper, "set_control_param"):
            response.success = False
            response.message = "Gripper not connected or set_control_param not available"
            return response
        try:
            # 约定：如果某个字段为 0，则表示“不修改”该参数
            stiffness = request.stiffness if request.stiffness != 0.0 else None
            kp = request.kp if request.kp != 0.0 else None
            ki = request.ki if request.ki != 0.0 else None
            kd = request.kd if request.kd != 0.0 else None
            self._gripper.set_control_param(
                stiffness=stiffness,
                kp=kp,
                ki=ki,
                kd=kd,
            )
            response.success = True
            response.message = "Control params updated"
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to set control params: {e}"
        return response

    def _on_get_control_param(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:  # noqa: ARG002
        if self._gripper is None or not hasattr(self._gripper, "get_control_param"):
            response.success = False
            response.message = "Gripper not connected or get_control_param not available"
            return response
        try:
            params = self._gripper.get_control_param()
            response.success = True
            response.message = str(params)
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to get control params: {e}"
        return response

    def _on_get_status(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:  # noqa: ARG002
        if self._gripper is None:
            response.success = False
            response.message = "Gripper not connected"
            return response
        try:
            status = self._gripper.get_gripper_status()
            response.success = True
            response.message = str(status)
        except Exception as e:  # noqa: BLE001
            response.success = False
            response.message = f"Failed to get status: {e}"
        return response

    # --- Action 回调 ---
    def _on_goal(self, goal_request: GripperCommand.Goal) -> GoalResponse:  # noqa: ARG002
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle) -> CancelResponse:  # noqa: ANN001
        self.get_logger().info("Received cancel request for GripperCommand")
        return CancelResponse.ACCEPT

    def _execute_gripper_command(self, goal_handle):  # noqa: ANN001
        goal: GripperCommand.Goal = goal_handle.request

        if self._gripper is None:
            self.get_logger().error("Gripper not connected, cannot execute command")
            result = GripperCommand.Result()
            result.reached_goal = False
            result.position = 0.0
            result.effort = 0.0
            goal_handle.abort()
            return result

        # ROS GripperCommand.position 语义：一般是“半宽（米）”，这里只做简单线性映射到 0~85mm。
        # 假设 0.0~0.085m 映射到 0~85mm
        target_width_m = goal.command.position
        target_mm = max(0.0, min(self._max_width_mm, target_width_m * 1000.0))

        self.get_logger().info(f"XenseGripper command: target {target_mm:.2f} mm")

        try:
            vmax = self._default_speed
            fmax = (
                self._default_force
                if goal.command.max_effort == 0.0
                else float(goal.command.max_effort)
            )

            # 使用同步位置命令（如果有），否则退化为 set_position
            if hasattr(self._gripper, "set_position_sync"):
                self._gripper.set_position_sync(
                    target_mm, vmax, fmax, tolerance=0.5, timeout=5.0
                )
            else:
                self._gripper.set_position(target_mm, vmax, fmax)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"set_position failed: {e}")
            result = GripperCommand.Result()
            result.reached_goal = False
            result.position = 0.0
            result.effort = 0.0
            goal_handle.abort()
            return result

        # 简单等待夹爪运动结束：轮询 status 并发布 feedback
        feedback_msg = GripperCommand.Feedback()
        elapsed = 0.0
        timeout = 5.0  # s
        while rclpy.ok() and elapsed < timeout:
            if goal_handle.is_cancel_requested:
                self.get_logger().info("GripperCommand canceled")
                goal_handle.canceled()
                result = GripperCommand.Result()
                result.reached_goal = False
                result.position = float(self._current_position_mm / 1000.0)
                result.effort = 0.0
                return result

            with self._lock:
                current_mm = self._current_position_mm
            feedback_msg.position = float(current_mm / 1000.0)
            feedback_msg.effort = 0.0
            goal_handle.publish_feedback(feedback_msg)

            if abs(current_mm - target_mm) < 1.0:  # 1mm 以内认为到达
                break

            time.sleep(self._feedback_period)
            elapsed += self._feedback_period

        result = GripperCommand.Result()
        with self._lock:
            result.position = float(self._current_position_mm / 1000.0)
        result.effort = 0.0
        result.reached_goal = abs(self._current_position_mm - target_mm) < 2.0

        goal_handle.succeed()
        return result

    # --- JointState + 状态 发布 ---
    def _publish_state_and_status(self) -> None:
        # JointState
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self._joint_names
        with self._lock:
            half = float(self._current_position_mm / 2000.0)  # mm -> m, 再一半
        js.position = [half, half]
        js.velocity = [0.0, 0.0]
        js.effort = [0.0, 0.0]
        self._js_pub.publish(js)

        # Diagnostic status
        if self._gripper is not None:
            try:
                status_dict = self._gripper.get_gripper_status()
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"get_gripper_status in timer failed: {e}")
                return

            diag = DiagnosticArray()
            diag.header.stamp = js.header.stamp
            st = DiagnosticStatus()
            st.name = "xense_gripper/status"
            st.level = DiagnosticStatus.OK
            st.message = "OK"
            for key, value in status_dict.items():
                kv = KeyValue()
                kv.key = str(key)
                kv.value = str(value)
                st.values.append(kv)
            diag.status.append(st)
            self._status_pub.publish(diag)


def main(args=None) -> None:  # noqa: ANN001
    rclpy.init(args=args)
    node = XenseGripperNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


