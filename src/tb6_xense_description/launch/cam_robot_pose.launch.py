""" Static transform publisher acquired via MoveIt 2 hand-eye calibration """
""" EYE-IN-HAND: gripper_tcp_link -> camera_color_frame """
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    nodes = [
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            output="log",
            arguments=[
                "--frame-id",
                "gripper_tcp_link",
                "--child-frame-id",
                "camera_color_frame",
                "--x",
                "-0.0478398",
                "--y",
                "0.0210877",
                "--z",
                "-0.253543",
                "--qx",
                "-0.00781417",
                "--qy",
                "-0.700531",
                "--qz",
                "-0.0131521",
                "--qw",
                "0.713458",
                # "--roll",
                # "0.232649",
                # "--pitch",
                # "-1.55288",
                # "--yaw",
                # "0.2505",
            ],
        ),
    ]
    return LaunchDescription(nodes)

