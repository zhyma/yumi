"""Dedicated guarded entry. Never start grippers, MoveIt or raw velocity forwarders."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    defaults = {
        "robot_ip": "127.0.0.1",
        "egm_local_ip": "127.0.0.1",
        "egm_left_port": "6510",
        "egm_right_port": "6511",
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("yumi_launch"), "launch", "yumi_bringup.launch.py"])),
            launch_arguments={
                **{k: LaunchConfiguration(k) for k in defaults},
                "hardware_plugin": "yumi_egm_hw/YumiEgmSystem",
                "egm_velocity": "true",
                "controllers": "velocity_controller",
                "start_gripper": "false",
                "use_rviz": "false",
                "controller_overrides": PathJoinSubstitution([
                    FindPackageShare("yumi_velocity_controller"), "config", "velocity.yaml"]),
            }.items()),
    ])
