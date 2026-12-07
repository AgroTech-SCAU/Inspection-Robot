"""Start the simulator, Nav2 and the whole-room coverage driver."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    sim_share = FindPackageShare("inspection_robot_sim")
    # A sweep does not care which way the chassis ends up facing, and the lanes
    # are too narrow for exact headings. The inspection mission keeps its own
    # tight tolerances.
    params = RewrittenYaml(
        source_file=PathJoinSubstitution([sim_share, "config", "nav2_params.yaml"]),
        param_rewrites={
            "yaw_goal_tolerance": "3.15",
            "xy_goal_tolerance": "0.20",
        },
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

    driver = Node(
        package="inspection_robot_mission",
        executable="coverage_driver",
        name="coverage_driver",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "map_yaml": LaunchConfiguration("map"),
            "spacing": ParameterValue(LaunchConfiguration("spacing"), value_type=float),
            "clearance": ParameterValue(LaunchConfiguration("clearance"), value_type=float),
            "waypoint_timeout": ParameterValue(LaunchConfiguration("waypoint_timeout"),
                                               value_type=float),
            "retry_missed": ParameterValue(LaunchConfiguration("retry_missed"),
                                           value_type=bool),
            "return_home": ParameterValue(LaunchConfiguration("return_home"),
                                          value_type=bool),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([sim_share, "maps", "room.yaml"]),
            description="生成覆盖路线的二维地图 YAML"),
        DeclareLaunchArgument(
            "spacing", default_value="0.9",
            description="途经点间距（米）"),
        DeclareLaunchArgument(
            "clearance", default_value="0.9",
            description="途经点与障碍的最小净空（米）"),
        DeclareLaunchArgument(
            "waypoint_timeout", default_value="45.0",
            description="单个途经点的超时时间（秒），超时后跳过"),
        DeclareLaunchArgument(
            "retry_missed", default_value="true",
            description="第一轮未到达的途经点是否再试一次"),
        DeclareLaunchArgument(
            "return_home", default_value="true",
            description="覆盖结束后是否返回原点"),
        DeclareLaunchArgument(
            "use_rviz", default_value="false", description="是否打开 RViz"),
        DeclareLaunchArgument(
            "viewer", default_value="false", description="是否打开 MuJoCo 交互窗口"),
        DeclareLaunchArgument(
            "records_dir",
            default_value=str(Path.cwd() / "inspection_records"),
            description="巡检图像与元数据保存目录"),
        navigation,
        # Give map_server, the ICP localizer and the Nav2 action servers time to activate.
        TimerAction(period=12.0, actions=[driver]),
    ])
