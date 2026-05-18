import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState


class FakeTrajectoryServer(Node):
    def __init__(self):
        super().__init__('fake_trajectory_server')

        self.joint_names = [
            'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6',
            'gripper_joint1', 'gripper_joint2',
        ]
        self.positions = [0.0] * len(self.joint_names)

        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.timer = self.create_timer(0.02, self._publish_joint_states)

        cb_group = ReentrantCallbackGroup()
        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            'tb6_arm_controller/follow_joint_trajectory',
            execute_callback=self._execute_cb,
            callback_group=cb_group,
        )
        self.get_logger().info('Fake trajectory server ready (no real hardware).')

    def _publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = list(self.positions)
        self.joint_pub.publish(msg)

    def _execute_cb(self, goal_handle):
        trajectory = goal_handle.request.trajectory
        joint_names = list(trajectory.joint_names)
        points = trajectory.points

        if points:
            last_point = points[-1]
            for i, name in enumerate(joint_names):
                if name in self.joint_names:
                    idx = self.joint_names.index(name)
                    if i < len(last_point.positions):
                        self.positions[idx] = last_point.positions[i]

        self.get_logger().info(
            f'Fake executed trajectory ({len(points)} points) -> jumped to final pose.')
        goal_handle.succeed()
        return FollowJointTrajectory.Result()


def main(args=None):
    rclpy.init(args=args)
    node = FakeTrajectoryServer()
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
