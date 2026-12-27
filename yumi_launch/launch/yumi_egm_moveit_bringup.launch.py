"""Start EGM position trajectories and MoveIt using the existing YuMi ROS API."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_ip", default_value="192.168.125.1"),
        DeclareLaunchArgument("egm_local_ip", default_value="127.0.0.1"),
        DeclareLaunchArgument("egm_velocity", default_value="false"),
        DeclareLaunchArgument("egm_left_port", default_value="6510"),
        DeclareLaunchArgument("egm_right_port", default_value="6511"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("yumi_launch"), "launch",
                "yumi_moveit_bringup.launch.py",
            ])),
            launch_arguments={
                "hardware_plugin": "yumi_egm_hw/YumiEgmSystem",
                "robot_ip": LaunchConfiguration("robot_ip"),
                "egm_local_ip": LaunchConfiguration("egm_local_ip"),
                "egm_velocity": LaunchConfiguration("egm_velocity"),
                "egm_left_port": LaunchConfiguration("egm_left_port"),
                "egm_right_port": LaunchConfiguration("egm_right_port"),
                "use_rviz": LaunchConfiguration("use_rviz"),
                # Gripper coexistence needs separate controller-side validation.
                "start_gripper": "false",
                "controller_overrides": PathJoinSubstitution([
                    FindPackageShare("yumi_control"), "config", "egm_controllers.yaml",
                ]),
            }.items(),
        ),
    ])
