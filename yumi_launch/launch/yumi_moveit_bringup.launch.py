from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ip = LaunchConfiguration("robot_ip")
    arm_port = LaunchConfiguration("arm_port")
    hardware_plugin = LaunchConfiguration("hardware_plugin")
    mock_initial_pose = LaunchConfiguration("mock_initial_pose")
    start_gripper = LaunchConfiguration("start_gripper")
    use_rviz = LaunchConfiguration("use_rviz")

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("yumi_launch"), "launch", "yumi_bringup.launch.py"]
            )
        ),
        launch_arguments={
            "robot_ip": robot_ip,
            "arm_port": arm_port,
            "hardware_plugin": hardware_plugin,
            "mock_initial_pose": mock_initial_pose,
            "controllers": "joint_traj_pos_controller_both",
            "start_gripper": start_gripper,
            # MoveIt starts its own RViz2 instance with MotionPlanning enabled.
            "use_rviz": "false",
        }.items(),
    )

    moveit = IncludeLaunchDescription(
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
            "robot_ip": robot_ip,
            "arm_port": arm_port,
            "hardware_plugin": hardware_plugin,
            "mock_initial_pose": mock_initial_pose,
            "use_rviz": use_rviz,
            "allow_trajectory_execution": "true",
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_ip", default_value="192.168.125.1"),
            DeclareLaunchArgument("arm_port", default_value="11002"),
            DeclareLaunchArgument(
                "hardware_plugin", default_value="yumi_hw/YumiRapidSystem"
            ),
            DeclareLaunchArgument("mock_initial_pose", default_value="zero"),
            DeclareLaunchArgument("start_gripper", default_value="false"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            bringup,
            moveit,
        ]
    )
