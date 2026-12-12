"""Mapping: robot.launch.py (de + lidar) + slam_toolbox.

ros2 launch c3_bringup mapping.launch.py
Luu ban do: ros2 run nav2_map_server map_saver_cli -f ~/atlas_data/maps/ten_ban_do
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
        include("robot.launch.py", {"port": LaunchConfiguration("port"),
                                    "lidar_port": LaunchConfiguration("lidar_port")}),
        # Doi controller + EKF len (co TF odom->base_footprint) roi moi bat SLAM
        TimerAction(period=5.0, actions=[include("slam.launch.py", {})]),
    ])
