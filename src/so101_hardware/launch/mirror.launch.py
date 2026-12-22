import json
import math
import os
from pathlib import Path

import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)

from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context):

    package_path = Path(
        get_package_share_directory("so101_hardware")
    )

    xacro_file = (
        package_path
        / "urdf"
        / "so101_real.urdf.xacro"
    )

    controllers_file = (
        package_path
        / "config"
        / "controllers.yaml"
    )

    rviz_file = (
        package_path
        / "config"
        / "mirror.rviz"
    )

    port = LaunchConfiguration("port").perform(context)

    robot_xml = xacro.process_file(
        str(xacro_file),
        mappings={
            "port": port,
        },
    ).toxml()

    robot_description = {
        "robot_description": ParameterValue(
            robot_xml,
            value_type=str,
        )
    }

    # This follower's measured zero corrections are specific to its calibration.
    joints = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
    offsets = {joint + "_deg": 0.0 for joint in joints}
    if IfCondition(LaunchConfiguration("corrected")).evaluate(context):
        default = Path.home() / (
            ".cache/huggingface/lerobot/calibration/robots/so_follower/"
            "my_awesome_follower_arm.json"
        )
        calibration = json.loads(Path(os.getenv("SO101_CALIBRATION_FILE") or default).read_text())
        fitted = json.loads((package_path / "config" / "joint_offsets.json").read_text())
        for joint in joints:
            fit = fitted[joint]
            if any(calibration[joint][k] != fit[k] for k in
                   ("id", "homing_offset", "range_min", "range_max")):
                raise RuntimeError(
                    f"{joint} calibration changed. Use corrected:=false until refitted."
                )
            value = float(fit["offset_deg"])
            if not math.isfinite(value) or abs(value) > 10.0:
                raise ValueError(f"Invalid offset for {joint}")
            offsets[joint + "_deg"] = value

    mirror_positions = Node(
        package="so101_hardware",
        executable="mirror_positions.py",
        parameters=[offsets],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        remappings=[("joint_states", "mirror/joint_states")],
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": False},
        ],
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            str(controllers_file),
            {"use_sim_time": False},
        ],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
    )

    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=[
            "-d",
            str(rviz_file),
        ],
        parameters=[
            {"use_sim_time": False},
        ],
        condition=IfCondition(
            LaunchConfiguration("rviz")
        ),
        output="screen",
    )

    return [
        mirror_positions,
        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster,
        rviz,
    ]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "port",
            default_value="/dev/ttyACM0",
        ),

        DeclareLaunchArgument(
            "rviz",
            default_value="true",
        ),

        DeclareLaunchArgument(
            "corrected",
            default_value="true",
            choices=["true", "false"],
            description="Apply the camera-fitted offsets to the RViz mirror only.",
        ),

        OpaqueFunction(
            function=launch_setup,
        ),
    ])
