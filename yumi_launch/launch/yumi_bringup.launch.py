from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context):
    controller_list = LaunchConfiguration("controllers").perform(context).strip()
    controllers = [] if controller_list == "none" else [
        name.strip()
        for name in controller_list.split(",")
        if name.strip()
    ]
    start_gripper = LaunchConfiguration("start_gripper").perform(context).lower() in (
        "true",
        "1",
        "yes",
    )
    robot_description = {
        "robot_description": Command(
            [
                FindExecutable(name="xacro"),
                " ",
                PathJoinSubstitution(
                    [FindPackageShare("yumi_description"), "urdf", "yumi.urdf.xacro"]
                ),
                " yumi_setup:=default enable_ros2_control:=true hardware_plugin:=",
                LaunchConfiguration("hardware_plugin"),
                " mock_initial_pose:=",
                LaunchConfiguration("mock_initial_pose"),
                " robot_ip:=",
                LaunchConfiguration("robot_ip"),
                " egm_left_port:=",
                LaunchConfiguration("egm_left_port"),
                " egm_right_port:=",
                LaunchConfiguration("egm_right_port"),
                " arm_port:=",
                LaunchConfiguration("arm_port"),
            ]
        )
    }
    controller_config = PathJoinSubstitution(
        [FindPackageShare("yumi_control"), "config", "controllers.yaml"]
    )
    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            namespace="yumi",
            output="screen",
            parameters=[robot_description],
            remappings=[("joint_states", "/joint_states")],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            namespace="yumi",
            output="screen",
            parameters=[controller_config] + ([LaunchConfiguration("controller_overrides")]
                if LaunchConfiguration("controller_overrides").perform(context) else []),
            remappings=[("~/robot_description", "/yumi/robot_description")],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager",
                "/yumi/controller_manager",
                "--controller-ros-args",
                "-r joint_states:=/yumi/joint_states",
            ],
            output="screen",
        ),
        Node(
            package="yumi_launch",
            executable="joint_state_aggregator.py",
            name="yumi_joint_state_publisher",
            output="screen",
        ),
    ]
    for controller in controllers:
        nodes.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    controller,
                    "--controller-manager",
                    "/yumi/controller_manager",
                ],
                output="screen",
            )
        )
    if start_gripper:
        nodes.append(
            Node(
                package="yumi_hw",
                executable="yumi_gripper_node",
                namespace="yumi",
                output="screen",
                parameters=[
                    {
                        "robot_ip": LaunchConfiguration("robot_ip"),
                        "state_port": ParameterValue(
                            LaunchConfiguration("gripper_state_port"), value_type=int
                        ),
                        "command_port": ParameterValue(
                            LaunchConfiguration("gripper_command_port"), value_type=int
                        ),
                    }
                ],
            )
        )
    nodes.append(
        Node(
            package="rviz2",
            executable="rviz2",
            name="yumi_rviz",
            output="screen",
            arguments=["-d", LaunchConfiguration("rviz_config")],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        )
    )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_ip", default_value="192.168.125.1"),
            DeclareLaunchArgument("arm_port", default_value="11002"),
            DeclareLaunchArgument("egm_left_port", default_value="6510"),
            DeclareLaunchArgument("egm_right_port", default_value="6511"),
            DeclareLaunchArgument("controller_overrides", default_value=""),
            DeclareLaunchArgument("gripper_state_port", default_value="13002"),
            DeclareLaunchArgument("gripper_command_port", default_value="13000"),
            DeclareLaunchArgument("hardware_plugin", default_value="yumi_hw/YumiRapidSystem"),
            DeclareLaunchArgument("mock_initial_pose", default_value="zero"),
            DeclareLaunchArgument(
                "controllers", default_value="joint_traj_pos_controller_both",
                description="Comma-separated motion controllers, or 'none' for state broadcaster only",
            ),
            DeclareLaunchArgument("start_gripper", default_value="true"),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz2 with the live YuMi state display",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("yumi_description"), "yumi.rviz"]
                ),
                description="RViz2 configuration file",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
