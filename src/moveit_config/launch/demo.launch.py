"""Start the MoveIt demo against the controller manager in Gazebo."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    package = "moveit_config"
    config = Path(get_package_share_directory(package)) / "config"
    cfg = (
        MoveItConfigsBuilder("so101_new_calib", package_name=package)
        .robot_description(file_path="config/so101_new_calib.urdf.xacro")
        .robot_description_semantic(file_path="config/so101_new_calib.srdf")
        .to_moveit_configs()
    )
    sim_time = {
        "use_sim_time": ParameterValue(
            LaunchConfiguration("use_sim_time"), value_type=bool
        )
    }
    actions = [
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="true", choices=["true", "false"]
        ),
    ]

    # Gazebo owns the manager and publishes the fixed mount through its launch file.
    for name in ("joint_state_broadcaster", "arm_controller", "gripper_controller"):
        actions.append(Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "-c", "/controller_manager",
                       "--controller-manager-timeout", "120", "--switch-timeout", "120"],
            output="screen",
        ))

    actions.append(Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[cfg.to_dict(), sim_time, {
            "allow_trajectory_execution": True,
            "moveit_manage_controllers": False,
            "publish_robot_description": False,
            "publish_robot_description_semantic": True,
            "publish_planning_scene": True,
            "publish_geometry_updates": True,
            "publish_state_updates": True,
            "publish_transforms_updates": True,
        }],
    ))
    rviz_config = config / "moveit.rviz"
    actions.append(Node(
        package="rviz2",
        executable="rviz2",
        name="rviz",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", str(rviz_config)] if rviz_config.is_file() else [],
        parameters=[cfg.robot_description, cfg.robot_description_semantic,
                    cfg.robot_description_kinematics, cfg.planning_pipelines,
                    cfg.joint_limits, sim_time],
        output="screen",
    ))
    return LaunchDescription(actions)
