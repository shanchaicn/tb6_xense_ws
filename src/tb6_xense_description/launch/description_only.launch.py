"""仅发布机器人描述（robot_state_publisher），不启动 RViz / joint_state_publisher_gui。"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('tb6_xense_description')
    default_model_path = os.path.join(pkg_share, 'urdf', 'tb6.urdf.xacro')

    model_arg = DeclareLaunchArgument(
        'model', default_value=default_model_path,
        description='Absolute path to robot urdf file',
    )
    ee_arg = DeclareLaunchArgument(
        'ee_id', default_value='xense_gripper', choices=['none', 'xense_gripper'],
        description='End effector ID to attach',
    )

    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('model'), ' ee_id:=', LaunchConfiguration('ee_id')]),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
    )

    return LaunchDescription([
        model_arg,
        ee_arg,
        robot_state_publisher_node,
    ])
