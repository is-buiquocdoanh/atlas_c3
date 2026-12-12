"""De robot + lidar (che do dieu khien tay). Web server bat cai nay khi khoi dong.

ros2 launch c3_bringup robot.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
        DeclareLaunchArgument("controllers_file",
                              default_value=PathJoinSubstitution([pkg, "config", "controllers.yaml"])),
        include("bringup.launch.py", {"port": LaunchConfiguration("port"),
                                      "controllers_file": LaunchConfiguration("controllers_file")}),
        include("lidar.launch.py", {"lidar_port": LaunchConfiguration("lidar_port")}),
    ])
