"""Run MoveIt against ros2_control's mock GenericSystem without Gazebo."""

from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    moveit_share = Path(get_package_share_directory("moveit_config"))
    xacro_file = moveit_share / "config/so101_new_calib.urdf.xacro"
    controller_file = moveit_share / "config/ros2_controllers.yaml"

    robot = ET.fromstring(xacro.process_file(str(xacro_file)).toxml())
    hardware_plugin = robot.find("ros2_control/hardware/plugin")
    if hardware_plugin is None:
        raise RuntimeError("No ros2_control hardware plugin found in robot description")
    hardware_plugin.text = "mock_components/GenericSystem"
    gazebo = robot.find("gazebo")
    if gazebo is not None:
        robot.remove(gazebo)
    description = ET.tostring(robot, encoding="unicode")

    demo_file = moveit_share / "launch/demo.launch.py"
    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true",
                              choices=["true", "false"]),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": description, "use_sim_time": False}],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[{"robot_description": description}, str(controller_file)],
            output="screen",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(demo_file)),
            launch_arguments={
                "use_rviz": LaunchConfiguration("use_rviz"),
                "use_sim_time": "false",
            }.items(),
        ),
    ])
