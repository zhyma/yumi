from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = PathJoinSubstitution(
        [FindPackageShare("yumi_launch"), "launch", "yumi_bringup.launch.py"]
    )
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={
                "hardware_plugin": "yumi_hw/YumiRapidSystem",
                "controllers": "none",
                "start_gripper": "false",
            }.items(),
        ),
    ])
