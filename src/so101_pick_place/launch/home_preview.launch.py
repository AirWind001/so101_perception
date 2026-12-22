"""Visualize the recorded seated departure, including any blocked start."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    model = Path(share("my_moveit_config")) / "urdf/so101_moveit.urdf"
    config = Path(share("so101_hardware")) / "config/mirror.rviz"
    follower = (Path.home() / ".cache/huggingface/lerobot/calibration/robots/"
                "so_follower/my_awesome_follower_arm.json")
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(model.read_text(), value_type=str)}],
             remappings=[("joint_states", "/home_preview/joint_states")]),
        Node(package="so101_pick_place", executable="home_replay", output="screen",
             parameters=[{"calibration": str(follower)}],
             on_exit=Shutdown(reason="Replay stopped")),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(config)],
             on_exit=Shutdown(reason="Preview closed")),
    ])
