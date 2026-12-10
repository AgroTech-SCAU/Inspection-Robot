from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_bridge(context, *args, **kwargs):
    records_dir = LaunchConfiguration("records_dir").perform(context)
    viewer = LaunchConfiguration("viewer").perform(context).lower() in ("true", "1", "yes")
    return [Node(
        package="inspection_robot_sim",
        executable="inspection_bridge",
        name="inspection_bridge",
        output="screen",
        arguments=["--viewer"] if viewer else [],
        parameters=[{
            "records_dir": records_dir,
            "contact_demo": ParameterValue(LaunchConfiguration("contact_demo"), value_type=bool),
        }],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "records_dir",
            default_value=str(Path.cwd() / "inspection_records"),
            description="巡检图像与元数据保存目录"),
        DeclareLaunchArgument(
            "contact_demo", default_value="false", description="启用 SerialArm-Core 触柱与实时误差演示"),
        DeclareLaunchArgument(
            "viewer", default_value="false",
            description="打开 MuJoCo 交互窗口，实时查看仿真"),
        OpaqueFunction(function=start_bridge),
    ])
