from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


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
                " robot_ip:=",
                LaunchConfiguration("robot_ip"),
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
            parameters=[controller_config],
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
                "-r joint_states:=/joint_states",
            ],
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
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_ip", default_value="192.168.125.1"),
            DeclareLaunchArgument("arm_port", default_value="11002"),
            DeclareLaunchArgument("gripper_state_port", default_value="13002"),
            DeclareLaunchArgument("gripper_command_port", default_value="13000"),
            DeclareLaunchArgument("hardware_plugin", default_value="yumi_hw/YumiRapidSystem"),
            DeclareLaunchArgument(
                "controllers", default_value="joint_traj_pos_controller_both",
                description="Comma-separated motion controllers, or 'none' for state broadcaster only",
            ),
            DeclareLaunchArgument("start_gripper", default_value="true"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
