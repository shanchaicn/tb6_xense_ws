"""
Grasp 桥接启动：description + RViz + grasp_bridge + 可选 RealSense/手眼 TF。

默认：fake:=true（关节滑块）, ee_id:=gripper（夹爪+相机）, 启动 description 与 RViz。
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_grasp = get_package_share_directory('tb6_xense_grasp')
    config = os.path.join(pkg_grasp, 'config', 'grasp_bridge.yaml')
    default_rviz_config = os.path.join(pkg_grasp, 'config', 'grasp_bridge.rviz')
    default_baseline = os.path.expanduser('~/tc6_xense/lib/graspnet-baseline')
    default_api = os.path.expanduser('~/tc6_xense/lib/graspnetAPI')

    # ---------- 全局参数 ----------
    actions = [
        DeclareLaunchArgument('fake', default_value='false', description='true: 启动 joint_state_publisher_gui 用滑块驱动关节'),
        DeclareLaunchArgument('ee_id', default_value='gripper', description='末端执行器：gripper / xense_gripper / none'),
        DeclareLaunchArgument('graspnet_baseline', default_value=default_baseline, description='graspnet-baseline 根目录'),
        DeclareLaunchArgument('graspnet_api', default_value=default_api, description='graspnetAPI 根目录'),
        DeclareLaunchArgument('launch_description', default_value='true', description='是否启动 description（robot_state_publisher）'),
        DeclareLaunchArgument('launch_realsense', default_value='true', description='是否启动 RealSense'),
        DeclareLaunchArgument('launch_handeye_tf', default_value='true', description='是否发布手眼静态 TF'),
        DeclareLaunchArgument('launch_rviz', default_value='true', description='是否启动 RViz（机器人+点云）'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz_config, description='RViz 配置文件路径，如 -d 所用'),
        DeclareLaunchArgument('launch_robot_state_broadcaster', default_value='true', description='是否启动 tb6_xense_robot_state_broadcaster（真机 /joint_states）'),
        DeclareLaunchArgument('launch_trajectory_bridge', default_value='true', description='是否启动 tb6_xense_move trajectory_bridge（真机 RPC 运动 / record-restore）'),
        DeclareLaunchArgument('launch_moveit', default_value='false', description='是否启动 MoveIt（move_group + MoveIt RViz）；为 true 时由 MoveIt 提供 description/broadcaster/trajectory_bridge 或 fake'),
        SetEnvironmentVariable(name='GRASPNET_BASELINE', value=LaunchConfiguration('graspnet_baseline')),
        SetEnvironmentVariable(name='GRASPNET_API', value=LaunchConfiguration('graspnet_api')),
        # conda 的 libstdc++ 版本低于系统版本，导致 RealSense 等 C++ 节点找不到 GLIBCXX_3.4.30
        SetEnvironmentVariable(name='LD_PRELOAD', value='/usr/lib/x86_64-linux-gnu/libstdc++.so.6'),
    ]

    # ---------- world TF ----------
    # 由 tb6_xense_description 的 URDF 提供 world->base_link 的固定关节，
    # 这里不再额外发布静态 TF，避免重复/冲突。

    # ---------- 可选：description（robot_state_publisher），内联不依赖单独 launch ----------
    try:
        pkg_desc = get_package_share_directory('tb6_xense_description')
        default_model = os.path.join(pkg_desc, 'urdf', 'tb6.urdf.xacro')
        actions.append(
            DeclareLaunchArgument('model', default_value=default_model, description='机器人 URDF/xacro 路径'),
        )
        # ee_id 已在全局参数中声明为 gripper
        robot_description = ParameterValue(
            Command(['xacro ', LaunchConfiguration('model'), ' ee_id:=', LaunchConfiguration('ee_id')]),
            value_type=str,
        )
        actions.append(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                parameters=[{'robot_description': robot_description}],
                condition=IfCondition(PythonExpression([
                    "'", LaunchConfiguration('launch_description'), "' == 'true' and '",
                    LaunchConfiguration('launch_moveit'), "' == 'false'",
                ])),
            ),
        )
    except Exception:
        pass

    # ---------- 可选：fake 关节（滑块）；launch_moveit 时由 MoveIt 提供 fake_trajectory_server，不重复启动 ----------
    actions.append(
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('fake'), "' == 'true' and '",
                LaunchConfiguration('launch_moveit'), "' == 'false'",
            ])),
        ),
    )

    # ---------- 可选：tb6_xense_robot_state_broadcaster（真机 /joint_states） ----------
    try:
        pkg_broadcaster = get_package_share_directory('tb6_xense_robot_state_broadcaster')
        broadcaster_config = os.path.join(pkg_broadcaster, 'config', 'robot_state_broadcaster.yaml')
        actions.append(
            Node(
                package='tb6_xense_robot_state_broadcaster',
                executable='robot_state_broadcaster_node',
                name='tb6_robot_state_broadcaster_node',
                output='screen',
                parameters=[broadcaster_config],
                condition=IfCondition(PythonExpression([
                    "'", LaunchConfiguration('launch_robot_state_broadcaster'), "' == 'true' and '",
                    LaunchConfiguration('launch_moveit'), "' == 'false'",
                ])),
            ),
        )
    except Exception:
        pass

    # ---------- 可选：tb6_xense_move trajectory_bridge（真机 RPC / FollowJointTrajectory / record-restore） ----------
    try:
        pkg_move = get_package_share_directory('tb6_xense_move')
        traj_config = os.path.join(pkg_move, 'config', 'trajectory_bridge.yaml')
        actions.append(
            Node(
                package='tb6_xense_move',
                executable='trajectory_bridge_node',
                name='trajectory_bridge_node',
                output='screen',
                parameters=[traj_config],
                condition=IfCondition(PythonExpression([
                    "'", LaunchConfiguration('launch_trajectory_bridge'), "' == 'true' and '",
                    LaunchConfiguration('launch_moveit'), "' == 'false'",
                ])),
            ),
        )
    except Exception:
        pass

    # ---------- 可选：MoveIt（move_group + MoveIt RViz）；自带 description / broadcaster / trajectory_bridge 或 fake_trajectory ----------
    try:
        pkg_moveit = get_package_share_directory('tb6_xense_moveit_config')
        moveit_launch = os.path.join(pkg_moveit, 'launch', 'moveit.launch.py')
        if os.path.isfile(moveit_launch):
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(moveit_launch),
                    condition=IfCondition(LaunchConfiguration('launch_moveit')),
                    launch_arguments=[
                        ('ee_id', LaunchConfiguration('ee_id')),
                        ('use_fake', LaunchConfiguration('fake')),
                    ],
                ),
            )
    except Exception:
        pass

    # ---------- 固定：grasp 桥接节点 ----------
    actions.append(
        Node(
            package='tb6_xense_grasp',
            executable='grasp_bridge_node',
            name='grasp_bridge_node',
            output='screen',
            parameters=[config],
        ),
    )

    # ---------- 可选：RealSense ----------
    try:
        pkg_rs = get_package_share_directory('realsense2_camera')
        rs_launch = os.path.join(pkg_rs, 'launch', 'rs_launch.py')
        if os.path.isfile(rs_launch):
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(rs_launch),
                    condition=IfCondition(LaunchConfiguration('launch_realsense')),
                    launch_arguments=[
                        ('camera_name', 'd435i_camera'),
                        ('pointcloud.enable', 'false'),
                        ('align_depth.enable', 'true'),
                        ('rgb_camera.color_profile', '640,480,60'),
                        ('depth_module.depth_profile', '640,480,60'),
                        ('enable_infra1', 'false'),
                    ],
                ),
            )
    except Exception:
        pass

    # ---------- 可选：手眼静态 TF ----------
    try:
        pkg_desc = get_package_share_directory('tb6_xense_description')
        handeye_launch = os.path.join(pkg_desc, 'launch', 'cam_robot_pose.launch.py')
        if os.path.isfile(handeye_launch):
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(handeye_launch),
                    condition=IfCondition(LaunchConfiguration('launch_handeye_tf')),
                ),
            )
    except Exception:
        pass

    # ---------- 可选：RViz（机器人 + 点云 /grasp/point_cloud） ----------
    actions.append(
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            condition=IfCondition(LaunchConfiguration('launch_rviz')),
        ),
    )

    return LaunchDescription(actions)
