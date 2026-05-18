""" 启动手眼标定静态 TF，并在 RViz 中显示（含 TF 坐标系） """
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("tb6_xense_description")
    rviz_config = os.path.join(pkg_share, "config", "urdf.rviz")
    cam_robot_pose_launch = os.path.join(pkg_share, "launch", "cam_robot_pose.launch.py")

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(cam_robot_pose_launch),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            additional_env={
                "LD_LIBRARY_PATH": "/opt/ros/humble/lib:/usr/lib/x86_64-linux-gnu",
                "QT_QPA_PLATFORM": "xcb",
            },
        ),
    ])
