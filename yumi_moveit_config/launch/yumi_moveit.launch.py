from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    robot_ip = LaunchConfiguration("robot_ip")
    arm_port = LaunchConfiguration("arm_port")
    hardware_plugin = LaunchConfiguration("hardware_plugin")
    mock_initial_pose = LaunchConfiguration("mock_initial_pose")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    allow_trajectory_execution = LaunchConfiguration("allow_trajectory_execution")

    moveit_config = (
        MoveItConfigsBuilder("yumi", package_name="yumi_moveit_config")
        .robot_description(
            mappings={
                "yumi_setup": "default",
                "enable_ros2_control": "true",
                "hardware_plugin": hardware_plugin,
                "mock_initial_pose": mock_initial_pose,
                "robot_ip": robot_ip,
                "arm_port": arm_port,
                "egm_local_ip": LaunchConfiguration("egm_local_ip"),
                "egm_velocity": LaunchConfiguration("egm_velocity"),
                "egm_left_port": LaunchConfiguration("egm_left_port"),
                "egm_right_port": LaunchConfiguration("egm_right_port"),
            }
        )
        .robot_description_semantic()
        .robot_description_kinematics()
        .joint_limits()
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"])
        .trajectory_execution(
            file_path="config/moveit_controllers.yaml",
            moveit_manage_controllers=True,
        )
        .planning_scene_monitor(
            publish_planning_scene=True,
            publish_geometry_updates=True,
            publish_state_updates=True,
            publish_transforms_updates=True,
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        .to_moveit_configs()
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "allow_trajectory_execution": allow_trajectory_execution,
                "monitor_dynamics": False,
            },
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="moveit_rviz",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_ip", default_value="192.168.125.1"),
            DeclareLaunchArgument("arm_port", default_value="11002"),
            DeclareLaunchArgument("egm_local_ip", default_value="127.0.0.1"),
            DeclareLaunchArgument("egm_velocity", default_value="false"),
            DeclareLaunchArgument("egm_left_port", default_value="6510"),
            DeclareLaunchArgument("egm_right_port", default_value="6511"),
            DeclareLaunchArgument(
                "hardware_plugin", default_value="yumi_hw/YumiRapidSystem"
            ),
            DeclareLaunchArgument("mock_initial_pose", default_value="zero"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=str(
                    Path(moveit_config.package_path) / "config" / "moveit.rviz"
                ),
            ),
            DeclareLaunchArgument("allow_trajectory_execution", default_value="true"),
            move_group,
            rviz,
        ]
    )
