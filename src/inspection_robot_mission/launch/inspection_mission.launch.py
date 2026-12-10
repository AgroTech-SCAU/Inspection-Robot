"""Start the simulator, Nav2 and the multi-station inspection mission"""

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
    mission_share = FindPackageShare("inspection_robot_mission")
    # The mission does not require a specific arrival heading: the arm's joint1
    # is recomputed from the yaw the chassis actually stopped at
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
            "contact_demo": LaunchConfiguration("contact_demo"),
            "records_dir": LaunchConfiguration("records_dir"),
        }.items())

    mission = Node(
        package="inspection_robot_mission",
        executable="mission_node",
        name="inspection_mission",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "autostart": LaunchConfiguration("autostart"),
            "exit_after_run": LaunchConfiguration("exit_after_run"),
            "continue_on_failure": LaunchConfiguration("continue_on_failure"),
            "nav_timeout_ms": LaunchConfiguration("nav_timeout_ms"),
            "inspect_timeout_ms": LaunchConfiguration("inspect_timeout_ms"),
            "stations_file": LaunchConfiguration("stations_file"),
            "records_dir": LaunchConfiguration("records_dir"),
        }],
    )

    inspector = Node(
        package="inspection_robot_mission",
        executable="three_view_inspector",
        name="three_view_inspector",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "contact_demo": ParameterValue(LaunchConfiguration("contact_demo"), value_type=bool),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "stations_file",
            default_value=PathJoinSubstitution(
                [mission_share, "config", "stations.yaml"]),
            description="多站巡检配置文件"),
        DeclareLaunchArgument(
            "autostart", default_value="true", description="启动后自动执行一轮巡检"),
        DeclareLaunchArgument(
            "continue_on_failure", default_value="true",
            description="单个站点失败后是否继续下一站"),
        DeclareLaunchArgument(
            "nav_timeout_ms", default_value="120000",
            description="单个站点导航超时（毫秒），超时后收臂并标记失败"),
        DeclareLaunchArgument(
            "inspect_timeout_ms", default_value="90000",
            description="三视角巡检服务超时（毫秒）"),
        DeclareLaunchArgument(
            "exit_after_run", default_value="false",
            description="一轮任务结束后退出 mission_node（无头测试用）"),
        DeclareLaunchArgument(
            "use_rviz", default_value="false", description="是否打开 RViz"),
        DeclareLaunchArgument(
            "contact_demo", default_value="false", description="启用 SerialArm-Core 触柱与实时误差演示"),
        DeclareLaunchArgument(
            "viewer", default_value="false", description="是否打开 MuJoCo 交互窗口"),
        DeclareLaunchArgument(
            "records_dir",
            default_value=str(Path.cwd() / "inspection_records"),
            description="按站点归档的图像、元数据和 manifest 目录"),
        navigation,
        inspector,
        # Give map_server, the ICP localizer and the Nav2 action servers time to activate
        TimerAction(period=35.0, actions=[mission]),
    ])
