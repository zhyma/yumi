from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("yumi_moveit_config"),
                            "launch",
                            "yumi_moveit.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "use_rviz": LaunchConfiguration("rviz"),
                    "allow_trajectory_execution": "false",
                }.items(),
            ),
        ]
    )
