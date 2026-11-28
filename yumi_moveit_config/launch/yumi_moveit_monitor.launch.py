from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def generate_launch_description():
    config = Path(get_package_share_directory("yumi_moveit_config")) / "config"
    model = Path(get_package_share_directory("yumi_description")) / "urdf" / "yumi.urdf.xacro"
    defaults = Path(get_package_share_directory("moveit_configs_utils")) / "default_configs"
    ompl = yaml.safe_load((defaults / "ompl_planning.yaml").read_text())
    ompl["planner_configs"] = {
        "RRTConnect": {"type": "geometric::RRTConnect"},
    }
    for group in ("left_arm", "right_arm", "both_arms"):
        ompl[group] = {
            "default_planner_config": "RRTConnect",
            "planner_configs": ["RRTConnect"],
        }
    parameters = {
        "robot_description": ParameterValue(
            Command([FindExecutable(name="xacro"), " ", str(model)]), value_type=str
        ),
        "robot_description_semantic": (config / "yumi.srdf").read_text(),
        "robot_description_kinematics": {
            group: {
                "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
                "kinematics_solver_timeout": 0.05,
            }
            for group in ("left_arm", "right_arm")
        },
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl,
    }
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[parameters, {
                "allow_trajectory_execution": False,
                "moveit_controller_manager":
                    "moveit_simple_controller_manager/MoveItSimpleControllerManager",
                "moveit_manage_controllers": False,
                "publish_planning_scene": True,
                "publish_geometry_updates": True,
                "publish_state_updates": True,
                "publish_transforms_updates": True,
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", str(config / "yumi_monitor.rviz")],
            parameters=[parameters],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
