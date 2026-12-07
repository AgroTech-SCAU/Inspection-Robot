"""Simulator, RViz and automatic replay of saved manual arm poses."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    sim_share = FindPackageShare("inspection_robot_sim")
    # Arrival heading is not needed; the replay node spins to the saved yaw.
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

    replay = Node(
        package="inspection_robot_mission",
        executable="replay_poses",
        name="pose_replay",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "poses_file": LaunchConfiguration("poses_file"),
            "records_dir": LaunchConfiguration("records_dir"),
            "dwell": LaunchConfiguration("dwell"),
            "loop": LaunchConfiguration("loop"),
            "capture": LaunchConfiguration("capture"),
            "navigate": LaunchConfiguration("navigate"),
            "nav_timeout_ms": LaunchConfiguration("nav_timeout_ms"),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "poses_file", default_value="",
            description="位姿文件；留空则使用 records_dir 下最新的 manual_poses_*.yaml"),
        DeclareLaunchArgument(
            "dwell", default_value="3.0", description="每个位姿停留秒数"),
        DeclareLaunchArgument(
            "loop", default_value="false", description="是否循环回放"),
        DeclareLaunchArgument(
            "capture", default_value="false", description="是否在每个位姿重新拍照"),
        DeclareLaunchArgument(
            "navigate", default_value="true",
            description="是否先导航到保存的底盘位姿再摆臂"),
        DeclareLaunchArgument(
            "nav_timeout_ms", default_value="120000",
            description="到拍摄位置的导航超时（毫秒）"),
        DeclareLaunchArgument(
            "use_rviz", default_value="true", description="是否打开 RViz"),
        DeclareLaunchArgument(
            "viewer", default_value="false", description="是否打开 MuJoCo 窗口"),
        DeclareLaunchArgument(
            "records_dir",
            default_value=str(Path.cwd() / "inspection_records"),
            description="手动拍摄记录目录"),
        navigation,
        TimerAction(period=12.0, actions=[replay]),
    ])
