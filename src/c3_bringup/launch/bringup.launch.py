"""Khoi dong de robot mecanum: ros2_control (ESP32) + controller + EKF.

ros2 launch c3_bringup bringup.launch.py port:=/dev/esp32
ros2 launch c3_bringup bringup.launch.py use_mock_hardware:=true   # khong can ESP32
ros2 launch c3_bringup bringup.launch.py port:=/tmp/ttyMEC          # dung sim_esp32
Lai: ros2 run teleop_twist_keyboard teleop_twist_keyboard   (phim shift = di ngang)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    port = LaunchConfiguration("port")
    use_mock = LaunchConfiguration("use_mock_hardware")
    use_ekf = LaunchConfiguration("use_ekf")
    pkg = FindPackageShare("c3_bringup")

    robot_description = {
        "robot_description": ParameterValue(
            Command([
                FindExecutable(name="xacro"), " ",
                PathJoinSubstitution([pkg, "urdf", "mecanum.urdf.xacro"]),
                " port:=", port, " use_mock_hardware:=", use_mock,
            ]),
            value_type=str,
        )
    }
    controllers = LaunchConfiguration("controllers_file")
    ekf = PathJoinSubstitution([pkg, "config", "ekf.yaml"])

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controllers],
        remappings=[("/mecanum_drive_controller/reference_unstamped", "/cmd_vel")],
        output="both",
    )
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="both",
    )

    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager"],
            output="both",
        )

    jsb = spawner("joint_state_broadcaster")
    imu = spawner("imu_sensor_broadcaster")
    drive = spawner("mecanum_drive_controller")
    # Bat controller banh sau khi joint_state_broadcaster da len
    drive_after_jsb = RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[drive, imu]))

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        parameters=[ekf],
        condition=IfCondition(use_ekf),
        output="both",
    )

    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/esp32", description="Cong serial ESP32"),
        DeclareLaunchArgument("use_mock_hardware", default_value="false"),
        DeclareLaunchArgument("controllers_file",
                              default_value=PathJoinSubstitution([pkg, "config", "controllers.yaml"]),
                              description="File cau hinh controller (web tao ban sao co thong so rieng)"),
        DeclareLaunchArgument("use_ekf", default_value="true",
                              description="false -> dat enable_odom_tf: true trong controllers.yaml"),
        control_node, rsp, jsb, drive_after_jsb, ekf_node,
    ])
