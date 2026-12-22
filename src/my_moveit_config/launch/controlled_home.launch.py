"""Bring up the five-axis home controller. No automatic physical execution."""
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory as share, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def setup(context):
    mode = LaunchConfiguration("transport").perform(context)
    port = LaunchConfiguration("port").perform(context)
    virtual = mode == "virtual"
    shuttle = LaunchConfiguration("shuttle").perform(context) == "true"
    if virtual and not (port.startswith("/dev/pts/") and port[9:].isdigit()):
        raise RuntimeError("Start with the virtual motor test harness")
    if not virtual and (port != "/dev/ttyACM0" or
                        LaunchConfiguration("enable").perform(context) != "physical_home"):
        raise RuntimeError("Physical command mode requires explicit enablement")
    pkg = Path(share("my_moveit_config"))
    cfg = MoveItConfigsBuilder("so101_new_calib", package_name="my_moveit_config").planning_pipelines(
        pipelines=["pilz_industrial_motion_planner"], default_planning_pipeline="pilz_industrial_motion_planner"
    ).to_moveit_configs().to_dict()
    root = ET.fromstring(cfg["robot_description"])
    if shuttle:
        cfg["pilz_industrial_motion_planner"]["request_adapters"].insert(0,"so101/DefaultPTP")
        table = ('<collision name="fixed_table"><origin xyz="0 0 -0.0275"/>'
                 '<geometry><box size="1.5 1.5 0.05"/></geometry></collision>')
        root.find("link[@name='base_link']").append(ET.fromstring(table))
        mode = "virtual_shuttle" if virtual else "physical_shuttle"
    system = root.find("ros2_control")
    system.set("name", "SO101Home")
    hardware = system.find("hardware")
    hardware.find("plugin").text = "so101_hardware/SO101Hardware"
    cal = Path.home()/".cache/huggingface/lerobot/calibration/robots/so_follower/my_awesome_follower_arm.json"
    for key, value in dict(port=port, calibration=str(cal), arm_transport=mode).items():
        ET.SubElement(hardware, "param", name=key).text = value
    jaw = system.find("joint[@name='gripper']")
    jaw.remove(jaw.find("command_interface"))
    for state in system.findall("joint/state_interface"):
        for param in state.findall("param"):
            state.remove(param)
    model = ET.tostring(root, encoding="unicode")
    cfg.update(robot_description=model, allow_trajectory_execution=True,
               moveit_manage_controllers=False, use_sim_time=False)
    manager = cfg["moveit_simple_controller_manager"]
    manager["controller_names"] = ["ur_manipulator_controller"]
    if shuttle:
        manager["ur_manipulator_controller"]["action_ns"] = "checked_ptp"
    manager.pop("gripper_controller", None)
    cfg["trajectory_execution.allowed_start_tolerance"] = .004
    preload = str(Path(get_package_prefix('moveit_simple_controller_manager')) /
                  'lib/libmoveit_simple_controller_manager.so')
    params = str(pkg/"config/ros2_controllers.yaml")
    result = [SetEnvironmentVariable("ROS_DOMAIN_ID", "83" if virtual else "84"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description":model}]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[params, {"hardware_components_initial_state.unconfigured": ["SO101Home"]}, *([{"update_rate":50}] if shuttle else [])], on_exit=Shutdown(reason="Controller manager exited")),
    ]
    after = [
        Node(package="controller_manager", executable="spawner", output="screen",
             arguments=["joint_state_broadcaster", "ur_manipulator_controller",
                        "--param-file",params, "--controller-manager-timeout","40"]),
        Node(package="moveit_ros_move_group", executable="move_group", parameters=[cfg],
             additional_env={"LD_PRELOAD":os.pathsep.join(filter(None,[preload,os.getenv("LD_PRELOAD")]))},
             output="screen", on_exit=Shutdown(reason="MoveIt exited")),
    ]
    if shuttle:
        after.append(LogInfo(msg="SIMULATION | Virtual motors" if virtual else
                             "PHYSICAL ARM | Execution enabled. Torque can remain ON after exit."))
        after.append(ExecuteProcess(cmd=[sys.executable,"-u",str(Path(__file__).with_name("checked_ptp.py"))],
                                    output="screen",on_exit=Shutdown(reason="Trajectory gate stopped")))
        if LaunchConfiguration("rviz").perform(context) == "true":
            after.append(Node(package="rviz2", executable="rviz2", parameters=[cfg],
                              arguments=["-d", str(pkg/"config/moveit.rviz")],
                              additional_env={"LD_PRELOAD":preload}, output="screen",
                              on_exit=Shutdown(reason="RViz closed. Torque may remain on.")))
    elif virtual:
        after.append(ExecuteProcess(cmd=[sys.executable,"-u",str(pkg/"launch/plan_srdf_home.py"),
                                          "virtual_controller"], output="screen",
                                     on_exit=Shutdown(reason="Virtual trial finished")))
    def activated(event, context):
        if context.is_shutdown:
            return []
        return after if event.returncode == 0 else [Shutdown(reason="Activation declined")]
    result.append(ExecuteProcess(cmd=[sys.executable, "-u", str(Path(__file__).with_name("activate_home.py"))],
                                 output="screen", on_exit=activated))
    return result


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("shuttle", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("port", default_value=""),
        DeclareLaunchArgument("transport", default_value="virtual", choices=["virtual","physical_home"]),
        DeclareLaunchArgument("enable", default_value=""),

        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE","LOCALHOST"),
        OpaqueFunction(function=setup)])
