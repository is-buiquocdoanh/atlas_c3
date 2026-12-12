"""Chi Nav2 (map_server + AMCL + navigation). Can robot.launch.py dang chay.

ros2 launch c3_bringup nav2.launch.py map:=/duong/dan/map.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("c3_bringup")
    nav2 = FindPackageShare("nav2_bringup")
    params = LaunchConfiguration("params_file")
    common = {"use_sim_time": "false", "params_file": params, "autostart": "true", "use_composition": "False"}

    def include(name, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav2, "launch", name])),
            launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=PathJoinSubstitution([pkg, "maps", "map1.yaml"])),
        DeclareLaunchArgument("params_file", default_value=PathJoinSubstitution([pkg, "config", "nav2_params.yaml"])),
        include("localization_launch.py", {**common, "map": LaunchConfiguration("map")}),
        include("navigation_launch.py", common),
    ])
