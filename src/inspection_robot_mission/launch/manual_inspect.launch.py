"""Simulator, navigation and the manual three-photo inspection workflow."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    sim_share = FindPackageShare("inspection_robot_sim")
    mission_share = FindPackageShare("inspection_robot_mission")
    # The manual workflow only needs to arrive near the plant; the exact heading
    # is irrelevant, so relaxed yaw avoids RPP grinding at the goal.
    params = RewrittenYaml(
        source_file=PathJoinSubstitution([sim_share, "config", "nav2_params.yaml"]),
        param_rewrites={"yaw_goal_tolerance": "3.15"},
        convert_types=True)

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([sim_share, "launch", "inspection_nav.launch.py"])),
        launch_arguments={
            "params_file": params,
            "use_rviz": LaunchConfiguration("use_rviz"),
            "viewer": LaunchConfiguration("viewer"),
            "records_dir": LaunchConfiguration("records_dir"),
        }.items())

    manual = Node(
        package="inspection_robot_mission",
        executable="manual_inspect",
        name="manual_inspect",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "station": LaunchConfiguration("station"),
            "stations_file": PathJoinSubstitution(
                [mission_share, "config", "stations.yaml"]),
            "nav_timeout_ms": LaunchConfiguration("nav_timeout_ms"),
        }],
    )

    image_view = Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        arguments=["/wrist/image_raw"],
        # rqt uses "/usr/bin/env python3"; with the MuJoCo venv active that picks
        # the venv interpreter, which has no PySide2. Force the system Python.
        additional_env={"PATH": "/usr/bin:/bin:/usr/sbin:/sbin"},
        condition=IfCondition(LaunchConfiguration("image_window")),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "station", default_value="group_a",
            description="先导航到该站点，图像归档到 records_dir/<station>/"),
        DeclareLaunchArgument(
            "nav_timeout_ms", default_value="120000",
            description="到站导航超时（毫秒）"),
        DeclareLaunchArgument(
            "use_rviz", default_value="true",
            description="是否打开 RViz（含 /wrist/image_raw 实时画面）"),
        DeclareLaunchArgument(
            "image_window", default_value="true",
            description="是否另开一个 rqt_image_view 大窗口显示腕部画面"),
        DeclareLaunchArgument(
            "viewer", default_value="true",
            description="是否打开 MuJoCo 窗口（Control 滑动条控制机械臂，按 C 拍照）"),
        DeclareLaunchArgument(
            "records_dir",
            default_value=str(Path.cwd() / "inspection_records"),
            description="手动拍摄图像的归档目录"),
        navigation,
        image_view,
        # Give Nav2's action servers time to activate before sending the goal.
        TimerAction(period=15.0, actions=[manual]),
    ])
