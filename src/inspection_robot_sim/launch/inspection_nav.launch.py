"""Bring up the MuJoCo bridge, Nav2 and the 3D point-cloud localizer

Navigation itself stays 2D: the multi-line lidar is used to localize against a
prior point-cloud map (``map -> odom``) and to feed the local voxel costmap
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_share = FindPackageShare("inspection_robot_sim")
    nav2_share = FindPackageShare("nav2_bringup")
    map_file = LaunchConfiguration("map")
    map_3d_file = LaunchConfiguration("map_3d")
    params_file = LaunchConfiguration("params_file")
    use_rviz = LaunchConfiguration("use_rviz")
    records_dir = LaunchConfiguration("records_dir")

    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([sim_share, "launch", "inspection_bridge.launch.py"])),
        launch_arguments={
            "records_dir": records_dir,
            "viewer": LaunchConfiguration("viewer"),
            "contact_demo": LaunchConfiguration("contact_demo"),
        }.items())

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[params_file, {"yaml_filename": map_file, "use_sim_time": True}],
    )

    map_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "autostart": True,
            "node_names": ["map_server"],
        }],
    )

    localizer = Node(
        package="inspection_robot_sim",
        executable="pointcloud_localizer",
        name="pointcloud_localizer",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "map_file": map_3d_file,
        }],
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([nav2_share, "launch", "navigation_launch.py"])),
        launch_arguments={
            "params_file": params_file,
            "use_sim_time": "true",
            "autostart": LaunchConfiguration("nav_autostart"),
            "use_composition": "False",
        }.items())

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", PathJoinSubstitution(
            [sim_share, "config", "inspection.rviz"])],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
        output="screen")

    return LaunchDescription([
        DeclareLaunchArgument(
            "nav_autostart", default_value="true",
            description="自动激活导航；由巡检节点按定位状态激活时关闭"),
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([sim_share, "maps", "room.yaml"]),
            description="Nav2 二维静态地图 YAML"),
        DeclareLaunchArgument(
            "map_3d",
            default_value=PathJoinSubstitution([sim_share, "maps", "room_3d.npz"]),
            description="ICP 定位使用的先验三维点云地图"),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([sim_share, "config", "nav2_params.yaml"]),
            description="Nav2 参数文件"),
        DeclareLaunchArgument(
            "use_rviz", default_value="false", description="是否打开 RViz"),
        DeclareLaunchArgument(
            "contact_demo", default_value="false", description="启用 SerialArm-Core 触柱与实时误差演示"),
        DeclareLaunchArgument(
            "viewer", default_value="false",
            description="是否打开 MuJoCo 交互窗口"),
        DeclareLaunchArgument(
            "records_dir",
            default_value=str(Path.cwd() / "inspection_records"),
            description="巡检图像与元数据保存目录"),
        bridge,
        map_server,
        map_lifecycle,
        localizer,
        navigation,
        rviz,
    ])
