"""Panda demo: MoveIt 2 with ManipulaPy as IK solver, on mock hardware only."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    panda = get_package_share_directory("moveit_resources_panda_moveit_config")
    kinematics = os.path.join(
        get_package_share_directory("manipulapy_bringup"), "config", "kinematics.yaml"
    )
    moveit = (
        MoveItConfigsBuilder("moveit_resources_panda")
        # Hard-coded, not a launch argument: this demo must never reach real hardware.
        .robot_description(
            file_path="config/panda.urdf.xacro",
            mappings={"ros2_control_hardware_type": "mock_components"},
        )
        .robot_description_semantic(file_path="config/panda.srdf")
        .robot_description_kinematics(file_path=kinematics)
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "python",
            default_value="/opt/manipulapy_venv/bin/python",
            description="Interpreter for manipulapy_node; it must be able to import ManipulaPy",
        ),
        DeclareLaunchArgument("rviz", default_value="true", description="Start RViz"),
        Node(
            package="manipulapy_ros",
            executable="manipulapy_node",
            exec_name="manipulapy_node",  # the prefix would name the process "python"
            prefix=LaunchConfiguration("python"),
            parameters=[moveit.robot_description],
            output="screen",
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            parameters=[moveit.to_dict()],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(panda, "launch", "moveit.rviz")],
            parameters=[
                moveit.robot_description,
                moveit.robot_description_semantic,
                moveit.robot_description_kinematics,
                moveit.planning_pipelines,
                moveit.joint_limits,
            ],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["--frame-id", "world", "--child-frame-id", "panda_link0"],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[moveit.robot_description],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[os.path.join(panda, "config", "ros2_controllers.yaml")],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "panda_arm_controller"],
        ),
    ])
