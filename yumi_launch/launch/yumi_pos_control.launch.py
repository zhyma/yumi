from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("yumi_launch"), "launch", "yumi_bringup.launch.py"]
                    )
                ),
                launch_arguments={
                    "controllers": "joint_group_pos_controller_l,joint_group_pos_controller_r"
                }.items(),
            )
        ]
    )
