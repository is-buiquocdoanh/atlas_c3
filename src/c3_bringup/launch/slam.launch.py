"""Chi slam_toolbox (mapping). Can robot.launch.py dang chay."""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("c3_bringup")
    return LaunchDescription([
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[PathJoinSubstitution([pkg, "config", "slam_toolbox_mapping.yaml"])],
            output="both",
        ),
    ])
