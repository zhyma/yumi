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
                " egm_local_ip:=", LaunchConfiguration("egm_local_ip"),
                " extended_egm_wait:=", LaunchConfiguration("extended_egm_wait"),
                " egm_velocity:=", LaunchConfiguration("egm_velocity"),
                " egm_left_port:=", LaunchConfiguration("egm_left_port"),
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
    manager_parameters = [controller_config]
    overrides = LaunchConfiguration("controller_overrides")
    if overrides.perform(context):
        manager_parameters.append(overrides)

    # The EGM plugin requires a single handover for both velocity controllers.
    # Reject mixed ownership before starting any spawners.
    groups = [[name] for name in controllers]
    if LaunchConfiguration("hardware_plugin").perform(context) == "yumi_egm_hw/YumiEgmSystem":
        velocity_enabled = LaunchConfiguration("egm_velocity").perform(context).lower() == "true"
        if velocity_enabled:
            manager_parameters.append({"enforce_command_limits": True})
        velocity_pair = {"joint_group_vel_controller_l", "joint_group_vel_controller_r"}
        if velocity_pair.intersection(controllers):
            if not velocity_enabled:
                raise ValueError("EGM velocity controllers require egm_velocity:=true")
            if len(controllers) != len(set(controllers)) or not set(controllers) <= velocity_pair:
                raise ValueError("Select the EGM velocity controllers without other controllers")
            groups = [controllers]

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
            parameters=manager_parameters,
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
    for group in groups:
        nodes.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    *group,
                    *(["--activate-as-group"] if len(group) > 1 else []),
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
            DeclareLaunchArgument("egm_local_ip", default_value="127.0.0.1"),
            DeclareLaunchArgument("extended_egm_wait", default_value="false", choices=["true","false"]),
            DeclareLaunchArgument("egm_velocity", default_value="false"),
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
