from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            Node(
                package="xense_gripper",
                executable="xense_gripper_node",
                name="xense_gripper",
                output="screen",
                parameters=[
                    {
                        # 请改成你实际的 MAC 地址，例如 "b6cb8bcf418c"
                        "mac_addr": "b6cb8bcf418c",
                        "default_speed": 80.0,
                        "default_force": 27.0,
                        "joint_names": [
                            "xense_finger_left_joint",
                            "xense_finger_right_joint",
                        ],
                        "state_publish_rate": 30,
                        "feedback_publish_rate": 10,
                    }
                ],
            )
        ]
    )

