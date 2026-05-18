import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # Use the description package for the URDF
    description_pkg_share = get_package_share_directory('tb6_xense_description')
    default_model_path = os.path.join(description_pkg_share, 'urdf', 'tb6.urdf.xacro')

    # Gazebo ROS launch
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros_pkg, 'launch', 'gazebo.launch.py'))
    )

    ee_arg = DeclareLaunchArgument(name='ee_id', default_value='none', choices=['none', 'xense_gripper'],
                                   description='End effector ID to attach')

    # Wrap the Command substitution with ParameterValue and value_type=str
    robot_description = ParameterValue(
        Command(['xacro ', default_model_path, ' ee_id:=', LaunchConfiguration('ee_id')]), 
        value_type=str
    )

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )

    # Spawn entity in Gazebo
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'tb6_xense', '-topic', 'robot_description'],
        output='screen'
    )

    return LaunchDescription([
        ee_arg,
        gazebo_launch,
        robot_state_publisher_node,
        spawn_entity
    ])
