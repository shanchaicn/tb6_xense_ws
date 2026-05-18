import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data
import yaml
import os
import threading
import sys
import time

from tb6_xense_sdk.true_topic import topic
from tb6_xense_sdk.true_topic import message

try:
    from xensegripper import XenseGripper
except ImportError:
    XenseGripper = None


class TB6RobotStateBroadcasterNode(Node):
    def __init__(self):
        super().__init__('tb6_robot_state_broadcaster_node')

        # Load zero offsets
        try:
            from ament_index_python.packages import get_package_share_directory
            pkg_share = get_package_share_directory('tb6_xense_robot_state_broadcaster')
            offset_file = os.path.join(pkg_share, 'config', 'zero_offsets.yaml')
        except Exception:
            offset_file = os.path.join(current_dir, '../../config/zero_offsets.yaml')

        self.zero_offsets = [0.0] * 6
        if os.path.exists(offset_file):
            with open(offset_file, 'r') as f:
                offsets_data = yaml.safe_load(f)
                for i in range(6):
                    self.zero_offsets[i] = float(offsets_data.get(f'joint{i+1}', 0.0))
            self.get_logger().info(f"Loaded zero offsets: {self.zero_offsets}")
        else:
            self.get_logger().warn(f"Could not find {offset_file}. Using zeros.")

        # Publisher
        self.joint_state_pub = self.create_publisher(JointState, 'joint_states', qos_profile_sensor_data)
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6',
                            'gripper_joint1', 'gripper_joint2']

        # Arm state cache (written by true_topic callback, read by console thread)
        self.state_lock = threading.Lock()
        self.latest_arm_positions = [0.0] * 6

        # Gripper state cache
        self.gripper_lock = threading.Lock()
        self.gripper_pos1 = 0.0
        self.gripper_pos2 = 0.0

        # Parameters
        self.enable_gripper_status = self.declare_parameter('enable_gripper_status', True).value
        self.gripper_poll_hz = float(self.declare_parameter('gripper_poll_hz', 2.0).value)
        self.enable_console_status = bool(self.declare_parameter('enable_console_status', True).value)
        # 0 = 不节流，随 true_topic 回调发布；>0 = 节流到该频率 (Hz)
        self.publish_hz = float(self.declare_parameter('publish_hz', 0.0).value)
        self._last_publish_time = 0.0

        # ── true_topic (arm) ──
        system_topic_options = topic.NodeOptions()
        system_topic_options.node_name = 'tb6_ros2_broadcaster_node'
        system_topic_options.sub_url = 'tcp://192.168.50.1:19091'
        self.get_logger().info(f"Connecting to true_topic at: {system_topic_options.sub_url}")

        self.system_topic_node = topic.Node(system_topic_options)
        if not self.system_topic_node.Start():
            self.get_logger().error("Failed to start true_topic node.")
        else:
            self.get_logger().info("true_topic node started successfully.")

        self.sub = self.system_topic_node.CreateSubscriptionRT(
            "system_rtstate", self.on_system_rtstate_update)
        self.sub_nrt = self.system_topic_node.CreateSubscriptionNRT(
            "system_nrtstate", lambda _: None)

        # ── Gripper (xensegripper SDK) ──
        self.gripper = None
        self.gripper_sdk_active = False
        self.stop_event = threading.Event()

        if self.enable_gripper_status:
            if XenseGripper is not None:
                try:
                    self.gripper = XenseGripper.create("b6cb8bcf418c")
                    self.gripper_sdk_active = True
                    self.get_logger().info("XenseGripper connected.")
                    t = threading.Thread(target=self._gripper_poll_worker, daemon=True)
                    t.start()
                except Exception as e:
                    self.get_logger().warn(f"XenseGripper connect failed: {e}")
            else:
                self.get_logger().warn("xensegripper package not found. Gripper status disabled.")
        else:
            self.get_logger().info(
                "Gripper status polling disabled (enable: enable_gripper_status:=true).")

        # ── Console status line ──
        if self.enable_console_status:
            threading.Thread(target=self._console_status_worker, daemon=True).start()

    # ── Gripper polling ──
    def _gripper_poll_worker(self):
        dt = max(0.1, 1.0 / self.gripper_poll_hz) if self.gripper_poll_hz > 0 else 0.5
        while not self.stop_event.is_set():
            try:
                status = self.gripper.get_gripper_status()
                if isinstance(status, dict) and 'position' in status:
                    g_pos_m = status['position'] / 1000.0
                    with self.gripper_lock:
                        self.gripper_pos1 = g_pos_m / 2.0
                        self.gripper_pos2 = g_pos_m / 2.0
            except Exception:
                pass
            time.sleep(dt)

    # ── Console status ──
    def _console_status_worker(self):
        while not self.stop_event.is_set():
            with self.state_lock:
                arm = list(self.latest_arm_positions)
            with self.gripper_lock:
                g1, g2 = self.gripper_pos1, self.gripper_pos2
            line = (
                f"J:[{arm[0]:+.3f},{arm[1]:+.3f},{arm[2]:+.3f},"
                f"{arm[3]:+.3f},{arm[4]:+.3f},{arm[5]:+.3f}] "
                f"G:[{g1:+.4f},{g2:+.4f}]"
            )
            sys.stdout.write("\r" + line.ljust(120))
            sys.stdout.flush()
            time.sleep(0.1)

    # ── Arm data callback ──
    def on_system_rtstate_update(self, tt):
        parm = message.SystemStateData()
        message.display_basic(tt, parm)

        if parm.models and parm.models_joints:
            joints_per_model = len(parm.models_joints) // len(parm.models)
            joints = parm.models_joints[:joints_per_model]

            if len(joints) >= 6:
                with self.gripper_lock:
                    g1, g2 = self.gripper_pos1, self.gripper_pos2

                # Only fall back to true_topic extra joints when SDK is NOT active
                if not self.gripper_sdk_active:
                    if len(joints) >= 8:
                        g1, g2 = joints[6].position, joints[7].position
                    elif len(joints) == 7:
                        g1 = g2 = joints[6].position

                positions = [
                    joints[0].position - self.zero_offsets[0],
                    joints[1].position - self.zero_offsets[1],
                    joints[2].position - self.zero_offsets[2],
                    joints[3].position - self.zero_offsets[3],
                    joints[4].position - self.zero_offsets[4],
                    joints[5].position - self.zero_offsets[5],
                    g1, g2
                ]

                with self.state_lock:
                    self.latest_arm_positions = positions[:6]

                # 可选节流：publish_hz > 0 时限制发布频率
                if self.publish_hz > 0:
                    now = self.get_clock().now().nanoseconds * 1e-9
                    if now - self._last_publish_time < 1.0 / self.publish_hz:
                        return
                    self._last_publish_time = now

                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = self.joint_names
                msg.position = positions
                self.joint_state_pub.publish(msg)

    def destroy_node(self):
        self.stop_event.set()
        if self.enable_console_status:
            sys.stdout.write("\n")
            sys.stdout.flush()
        self.get_logger().info("Shutting down...")
        if hasattr(self, 'system_topic_node') and self.system_topic_node:
            self.system_topic_node.Shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TB6RobotStateBroadcasterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
