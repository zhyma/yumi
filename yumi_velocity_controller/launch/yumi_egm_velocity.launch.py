"""Dedicated guarded entry. Never start grippers, MoveIt or raw velocity forwarders."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    defaults = {
        "robot_ip": "127.0.0.1",
        "egm_local_ip": "127.0.0.1",
        "egm_left_port": "6510",
        "egm_right_port": "6511",
    }
    # Pendant confirmation can occur long after launch. Measure incoming
    # feedback, not wall time since launch. Leave final admission to the driver.
    gate = Node(package="yumi_velocity_controller", executable="wait_for_feedback.py",
                output="screen")

    def spawn_once(event, context):
        if context.is_shutdown or event.returncode != 0:
            return []
        return [Node(package="controller_manager", executable="spawner", output="screen",
                     arguments=["velocity_controller", "-c", "/yumi/controller_manager"])]

    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=spawn_once)),
        DeclareLaunchArgument("velocity_config", default_value="velocity.yaml",
                              choices=["velocity.yaml", "line_10.yaml", "line_30.yaml"]),
        gate,
        *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("yumi_launch"), "launch", "yumi_bringup.launch.py"])),
            launch_arguments={
                **{k: LaunchConfiguration(k) for k in defaults},
                "hardware_plugin": "yumi_egm_hw/YumiEgmSystem",
                "egm_velocity": "true",
                "extended_egm_wait": "true",
                "controllers": "none",
                "start_gripper": "false",
                "use_rviz": "false",
                "controller_overrides": PathJoinSubstitution([
                    FindPackageShare("yumi_velocity_controller"), "config", LaunchConfiguration("velocity_config")]),
            }.items()),
    ])
