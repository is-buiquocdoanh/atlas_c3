"""Navigation: robot.launch.py (de + lidar) + Nav2 tren ban do co san.

ros2 launch c3_bringup navigation.launch.py                         # map mac dinh maps/map1.yaml
ros2 launch c3_bringup navigation.launch.py map:=/duong/dan/map.yaml
rviz2 -d $(ros2 pkg prefix c3_bringup)/share/c3_bringup/rviz/navigation.rviz
(Hoac dung web: http://<ip-robot>:8080)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("c3_bringup")

    def include(name, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([pkg, "launch", name])),
            launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/esp32"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/ydlidar"),
        DeclareLaunchArgument("map", default_value=PathJoinSubstitution([pkg, "maps", "map1.yaml"])),
        DeclareLaunchArgument("params_file", default_value=PathJoinSubstitution([pkg, "config", "nav2_params.yaml"])),
        include("robot.launch.py", {"port": LaunchConfiguration("port"),
                                    "lidar_port": LaunchConfiguration("lidar_port")}),
        TimerAction(period=5.0, actions=[include("nav2.launch.py", {
            "map": LaunchConfiguration("map"), "params_file": LaunchConfiguration("params_file")})]),
    ])
