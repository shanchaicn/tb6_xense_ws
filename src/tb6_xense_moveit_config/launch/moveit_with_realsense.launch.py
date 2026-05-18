import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import yaml


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as f:
            return yaml.safe_load(f)
    except EnvironmentError:
        return None


def generate_launch_description():
    ee_id = LaunchConfiguration("ee_id")
    use_fake = LaunchConfiguration("use_fake")
    use_rviz_config = LaunchConfiguration("use_rviz_config", default="true")

    ee_id_arg = DeclareLaunchArgument(
        "ee_id",
        default_value="xense_gripper",
        description="End-effector id: none or xense_gripper",
    )

    use_fake_arg = DeclareLaunchArgument(
        "use_fake",
        default_value="false",
        description="Use fake hardware (no real robot connection)",
    )

    use_rviz_config_arg = DeclareLaunchArgument(
        "use_rviz_config",
        default_value="true",
        description="If false, start RViz2 without moveit.rviz (to rule out config file issues)",
    )

    # --- Robot description (URDF) ---
    xacro_file = os.path.join(
        get_package_share_directory("tb6_xense_description"),
        "urdf",
        "tb6.urdf.xacro",
    )
    robot_description_content = Command(
        [FindExecutable(name="xacro"), " ", xacro_file, " ee_id:=", ee_id]
    )
    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content, value_type=str
        ),
    }

    # --- SRDF ---
    moveit_config_pkg = get_package_share_directory("tb6_xense_moveit_config")
    srdf_file = os.path.join(moveit_config_pkg, "config", "tb6.srdf")
    with open(srdf_file, "r") as f:
        srdf_content = f.read()
    robot_description_semantic = {"robot_description_semantic": srdf_content}

    # --- Kinematics ---
    kinematics_yaml = load_yaml(
        "tb6_xense_moveit_config", "config/kinematics.yaml"
    )

    # --- Joint limits ---
    joint_limits_yaml = load_yaml(
        "tb6_xense_moveit_config", "config/joint_limits.yaml"
    )
    joint_limits = {"robot_description_planning": joint_limits_yaml}

    # --- OMPL planning pipeline ---
    ompl_planning_yaml = load_yaml(
        "tb6_xense_moveit_config", "config/ompl_planning.yaml"
    )
    ompl_planning_pipeline_config = {
        "move_group": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": "default_planner_request_adapters/AddTimeOptimalParameterization "
            "default_planner_request_adapters/ResolveConstraintFrames "
            "default_planner_request_adapters/FixWorkspaceBounds "
            "default_planner_request_adapters/FixStartStateBounds "
            "default_planner_request_adapters/FixStartStateCollision "
            "default_planner_request_adapters/FixStartStatePathConstraints",
            "start_state_max_bounds_error": 0.1,
        }
    }
    ompl_planning_pipeline_config["move_group"].update(ompl_planning_yaml)

    # --- Trajectory execution (MoveIt controller manager) ---
    controllers_yaml = load_yaml(
        "tb6_xense_moveit_config", "config/controllers.yaml"
    )
    moveit_controllers = {
        "moveit_simple_controller_manager": controllers_yaml,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
    }

    trajectory_execution = {
        "moveit_manage_controllers": False,
        "trajectory_execution.allowed_execution_duration_scaling": 10.0,
        "trajectory_execution.allowed_goal_duration_margin": 2.0,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }

    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    # --- MoveIt nodes ---
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits,
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
        ],
    )

    rviz_env = {
        "LD_LIBRARY_PATH": "/opt/ros/humble/lib:/opt/ros/humble/opt/rviz_ogre_vendor/lib:/usr/lib/x86_64-linux-gnu:"
        + os.environ.get("LD_LIBRARY_PATH", ""),
        "QT_QPA_PLATFORM": "xcb",
        "CONDA_PREFIX": "",
        "PATH": "/usr/bin:/opt/ros/humble/bin:" + os.environ.get("PATH", ""),
    }
    rviz_config = os.path.join(moveit_config_pkg, "rviz", "moveit.rviz")
    rviz_node_with_config = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            ompl_planning_pipeline_config,
            kinematics_yaml,
        ],
        additional_env=rviz_env,
        condition=IfCondition(use_rviz_config),
    )
    rviz_node_no_config = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=[],
        parameters=[
            robot_description,
            robot_description_semantic,
            ompl_planning_pipeline_config,
            kinematics_yaml,
        ],
        additional_env=rviz_env,
        condition=UnlessCondition(use_rviz_config),
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    trajectory_bridge_node = Node(
        package="tb6_xense_move",
        executable="trajectory_bridge_node",
        name="trajectory_bridge_node",
        output="screen",
        condition=UnlessCondition(use_fake),
    )

    robot_state_broadcaster_node = Node(
        package="tb6_xense_robot_state_broadcaster",
        executable="robot_state_broadcaster_node",
        name="tb6_robot_state_broadcaster_node",
        output="screen",
        parameters=[
            {
                "enable_gripper_status": True,
                "enable_console_status": False,
            }
        ],
        condition=UnlessCondition(use_fake),
    )

    fake_trajectory_server_node = Node(
        package="tb6_xense_move",
        executable="fake_trajectory_server",
        name="fake_trajectory_server",
        output="screen",
        condition=IfCondition(use_fake),
    )

    # --- RealSense camera (rs_launch.py) ---
    try:
        realsense_share = get_package_share_directory("realsense2_camera")
        rs_launch = os.path.join(realsense_share, "launch", "rs_launch.py")
        realsense_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs_launch),
            launch_arguments={
                "color_width": "640",
                "color_height": "480",
                "color_fps": "60",
                "depth_width": "640",
                "depth_height": "480",
                "depth_fps": "60",
                "enable_infra1": "false",
            }.items(),
        )
    except Exception:
        realsense_launch = None

    actions = [
        ee_id_arg,
        use_fake_arg,
        use_rviz_config_arg,
        robot_state_publisher_node,
        robot_state_broadcaster_node,
        fake_trajectory_server_node,
        move_group_node,
        trajectory_bridge_node,
        rviz_node_with_config,
        rviz_node_no_config,
    ]
    if realsense_launch is not None:
        actions.append(realsense_launch)

    return LaunchDescription(actions)

