"""Bring up inspection capabilities without a second mission scheduler"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    launch = PathJoinSubstitution([
        FindPackageShare("inspection_robot_mission"), "launch", "inspection_mission.launch.py"])
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch),
            launch_arguments={"at_mode": "true", "autostart": "false"}.items()),
    ])
