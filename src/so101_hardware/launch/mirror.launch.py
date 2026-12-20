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

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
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

        OpaqueFunction(
            function=launch_setup,
        ),
    ])