"""Lidar YDLIDAR X3 Pro -> /scan (frame laser_link). Dung chung cho mapping va navigation."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("c3_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("lidar_port", default_value="/dev/ydlidar", description="Cong serial lidar"),
        Node(
            package="ydlidar_ros2_driver",
            executable="ydlidar_ros2_driver_node",
            name="ydlidar_ros2_driver_node",
            parameters=[PathJoinSubstitution([pkg, "config", "ydlidar_x3pro.yaml"]),
                        {"port": LaunchConfiguration("lidar_port")}],
            output="both",
        ),
    ])
