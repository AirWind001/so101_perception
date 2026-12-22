"""Isolated simulation of the SRDF home goal. No controller or hardware."""
from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable,
                            Shutdown)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    pkg = Path(share("my_moveit_config"))
    params = (MoveItConfigsBuilder("so101_new_calib", package_name="my_moveit_config")
              .planning_pipelines(pipelines=["pilz_industrial_motion_planner"],
                                  default_planning_pipeline="pilz_industrial_motion_planner")
              .to_moveit_configs().to_dict())
    model = (pkg / "urdf/so101_moveit.urdf").read_text()
    params.update(robot_description=model, allow_trajectory_execution=False,
                  moveit_manage_controllers=False, use_sim_time=False,
                  publish_robot_description_semantic=True)
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("start", default_value="measured",
                              choices=["measured", "example"]),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "79"),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
        Node(package="moveit_ros_move_group", executable="move_group",
             parameters=[params], output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": model}],
             remappings=[("joint_states", "/srdf_preview/states")]),
        ExecuteProcess(cmd=[sys.executable, "-u", str(pkg / "launch/plan_srdf_home.py"),
                            LaunchConfiguration("start")], output="screen",
                       on_exit=Shutdown(reason="Plan check ended")),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(
             pkg / "config/srdf_home.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz")),
             on_exit=Shutdown(reason="RViz closed")),
    ])
