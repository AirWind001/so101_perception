"""Spawn the SO-101 in a Gazebo Harmonic empty world."""

import os
import xacro
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def robot_xml(share):
    """Prepare the simulation model in memory, preserving the MoveIt URDF."""

    config = Path(get_package_share_directory("moveit_config")) / "config"

    for filename in ("ros2_controllers.yaml", "initial_positions.yaml"):
        if not (config / filename).is_file():
            raise FileNotFoundError(config / filename)

    model = xacro.process_file(str(config / "so101_new_calib.urdf.xacro"))
    robot = ET.fromstring(model.toxml())

    if robot.findtext("ros2_control/hardware/plugin") != "gz_ros2_control/GazeboSimSystem":
        raise RuntimeError(
            "Expected GazeboSimSystem. Rebuild and source moveit_config."
        )

    for mesh in robot.iter("mesh"):
        uri = mesh.attrib["filename"]

        if uri.startswith("assets/"):
            uri = "package://so101_description/urdf/" + uri
            mesh.set("filename", uri)

        if uri.startswith("package://so101_description/"):
            path = share / uri.removeprefix("package://so101_description/")

            if not path.is_file():
                raise FileNotFoundError(f"Missing SO-101 mesh: {path}")

    if robot.find("link[@name='world']") is None:
        ET.SubElement(robot, "link", name="world")

        mount = ET.SubElement(
            robot, "joint", name="table_mount", type="fixed"
        )

        ET.SubElement(mount, "parent", link="world")
        ET.SubElement(mount, "child", link="base_link")
        ET.SubElement(mount, "origin", xyz="0 0 0.0024", rpy="0 0 0")

    return ET.tostring(robot, encoding="unicode")


def start_sim(context):
    """Configure and launch the Gazebo simulation."""

    share = Path(get_package_share_directory("so101_description"))
    gz_share = Path(get_package_share_directory("ros_gz_sim"))

    # Read launch arguments
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    paused = LaunchConfiguration("paused").perform(context).lower() == "true"

    # Configure Gazebo command-line arguments
    gz_args = []

    if not gui:
        gz_args.append("-s")
    else:
        gz_args.extend([
            "--gui-config",
            str(Path.home() / ".gz/sim/8/so101.config"),
        ])

    if not paused:
        gz_args.append("-r")

    gz_args.append("empty.sdf")

    # Configure Gazebo resource paths
    paths = [
        str(share.parent),
        os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
    ]

    # Generate robot description
    description = ParameterValue(robot_xml(share), value_type=str)

    return [
        # Gazebo resource path
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH",
            os.pathsep.join(filter(None, paths)),
        ),

        # Launch Gazebo
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(gz_share / "launch" / "gz_sim.launch.py")
            ),
            launch_arguments={
                "gz_args": " ".join(gz_args),
                "on_exit_shutdown": "true",
            }.items(),
        ),

        # Publish robot description and TF
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {
                    "robot_description": description,
                    "use_sim_time": True,
                }
            ],
            output="screen",
        ),

        # Spawn SO-101 robot in Gazebo
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-name", "so101_new_calib",
                "-topic", "/robot_description",
            ],
            output="screen",
        ),

        # Bridge Gazebo simulation clock to ROS 2
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            ],
            output="screen",
        ),
        # Start MoveIt after Gazebo. Its controller spawners wait for Gazebo's controller manager.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(
                    Path(get_package_share_directory("moveit_config"))
                    / "launch"
                    / "demo.launch.py"
                )
            ),
            launch_arguments={
                "use_rviz": LaunchConfiguration("use_rviz"),
            }.items(),
        ),
    ]


def generate_launch_description():
    """Declare launch arguments and start the simulation."""

    return LaunchDescription([
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            choices=["true", "false"],
            description="Enable the Gazebo graphical user interface.",
        ),

        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            choices=["true", "false"],
            description="Start the MoveIt RViz interface.",
        ),

        DeclareLaunchArgument(
            "paused",
            default_value="false",
            choices=["true", "false"],
            description="Start Gazebo with physics paused.",
        ),

        OpaqueFunction(function=start_sim),
    ])