import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_share = get_package_share_directory('tb6_xense_description')
    default_model_path = os.path.join(pkg_share, 'urdf', 'tb6.urdf.xacro')
    default_rviz_config_path = os.path.join(pkg_share, 'config', 'urdf.rviz')
    
    fake_arg = DeclareLaunchArgument(name='fake', default_value='false', choices=['true', 'false'],
                                     description='If true: show RViz + joint_state_publisher_gui (sliders). If false: no joint publisher, wait for real hardware /joint_states')
    model_arg = DeclareLaunchArgument(name='model', default_value=default_model_path,
                                      description='Absolute path to robot urdf file')
    rviz_arg = DeclareLaunchArgument(name='rvizconfig', default_value=default_rviz_config_path,
                                     description='Absolute path to rviz config file')
    ee_arg = DeclareLaunchArgument(name='ee_id', default_value='none', choices=['none', 'xense_gripper'],
                                   description='End effector ID to attach')

    # Wrap the Command substitution with ParameterValue and value_type=str
    # We pass the ee_id argument to xacro
    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('model'), ' ee_id:=', LaunchConfiguration('ee_id')]), 
        value_type=str
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )

    # fake=true: 用 GUI 滑块发布关节状态; fake=false: 不发布，等真机 /joint_states
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        condition=IfCondition(LaunchConfiguration('fake'))
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')]
    )

    return LaunchDescription([
        fake_arg,
        model_arg,
        rviz_arg,
        ee_arg,
        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        rviz_node
    ])
