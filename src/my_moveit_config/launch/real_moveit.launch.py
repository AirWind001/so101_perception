"""Live SO-101 feedback, RViz and MoveIt planning. Passive by default."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def live_view():
    package = Path(share("my_moveit_config"))
    hardware = Path(share("so101_hardware"))
    cfg = MoveItConfigsBuilder("so101_new_calib", package_name="my_moveit_config").planning_pipelines(
        pipelines=["ompl", "pilz_industrial_motion_planner"],
        default_planning_pipeline="pilz_industrial_motion_planner"
    ).to_moveit_configs().to_dict()
    cfg["pilz_industrial_motion_planner"]["request_adapters"].insert(0,"so101/DefaultPTP")
    model = (package / "urdf/so101_moveit.urdf").read_text()
    # Tabletop at the calibrated base mounting height, as in home_geometry.
    table = ('<collision name="fixed_table"><origin xyz="0 0 -0.0275"/>'
             '<geometry><box size="1.5 1.5 0.05"/></geometry></collision>')
    import xml.etree.ElementTree as ET
    root = ET.fromstring(model)
    root.find("link[@name='base_link']").append(ET.fromstring(table))
    cfg.update(robot_description=ET.tostring(root, encoding="unicode"),
               allow_trajectory_execution=False, moveit_manage_controllers=False,
               use_sim_time=False, publish_robot_description_semantic=True)
    lib = Path(get_package_prefix("moveit_simple_controller_manager")) / "lib"
    env = {"LD_PRELOAD": os.pathsep.join(filter(None, [
        str(lib / "libmoveit_simple_controller_manager.so"), os.getenv("LD_PRELOAD")]))}
    joints = [("joint_states", "/mirror/joint_states")]
    return [
        LogInfo(msg="READ ONLY | Live feedback and Plan only. Physical execution is disabled."),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "85"),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
        GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(hardware / "launch/mirror.launch.py")),
            launch_arguments={"rviz":"false", "corrected":"true",
                              "port":LaunchConfiguration("port")}.items())]),
        Node(package="moveit_ros_move_group", executable="move_group",
             parameters=[cfg], remappings=joints, additional_env=env,
             output="screen", on_exit=Shutdown(reason="MoveIt closed")),
        Node(package="my_moveit_config", executable="plan_view", arguments=["-d",str(package/"config/moveit.rviz")],
             remappings=joints, parameters=[cfg], output="screen",
             condition=IfCondition(LaunchConfiguration("rviz")),
             on_exit=Shutdown(reason="RViz closed")),
    ]


def start(context):
    mode = LaunchConfiguration("mode").perform(context)
    execute = LaunchConfiguration("execute").perform(context) == "true"
    if (mode == "plan" and not execute) or (mode == "home" and not execute):
        return live_view()
    port = LaunchConfiguration("port").perform(context)
    pkg = Path(share("my_moveit_config"))
    def include(name, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(pkg / "launch" / name)),
            launch_arguments=dict(port=port, **args).items())
    if mode == "plan":
        return [include("controlled_home.launch.py", transport="physical_home",
                        enable="physical_home", shuttle="true", rviz="true")]
    if mode == "home":
        return [include("controlled_home.launch.py", transport="physical_home",
                        enable="physical_home")]
    if mode == "run":
        # The application advertises its own cycle launch. Core modes do
        # not discover or import any application package.
        from ament_index_python.resources import get_resources, get_resource
        providers = get_resources("so101_cycle_provider")
        if len(providers) != 1:
            raise RuntimeError("mode:=run needs exactly one installed SO-101 cycle provider")
        provider = next(iter(providers))
        entry, _ = get_resource("so101_cycle_provider", provider)
        if entry.strip() != "real.launch.py":
            raise RuntimeError("Unsupported cycle launch entry")
        pkg = Path(share(provider))
        return [include(entry.strip(), mode="cycle" if execute else "cycle_check")]
    if mode == "release" and not execute:
        raise RuntimeError("Torque release requires execute:=true and a stable seated arm")
    if port != "/dev/ttyACM0":
        raise RuntimeError("Expected physical SO-101 port")
    calibration = Path.home()/".cache/huggingface/lerobot/calibration/robots/so_follower/my_awesome_follower_arm.json"
    operation = "release" if mode == "release" else ("return" if execute else "check")
    if mode == "recover":
        operation = "recover" if execute else "recover_check"
    def finished(event, context):
        if event.returncode and not context.is_shutdown:
            raise RuntimeError("Request stopped. Verify pose and torque before handling.")
        return [Shutdown(reason="Request complete")]
    program = Path(get_package_prefix("so101_hardware"))/"lib/so101_hardware/return_sit"
    return [ExecuteProcess(cmd=[str(program),operation,port,str(calibration)],
                           output="screen", on_exit=finished)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="plan",
                              choices=["plan","sit","home","run","release","recover"]),
        DeclareLaunchArgument("execute", default_value="false", choices=["true","false"]),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true","false"]),
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0"),
        OpaqueFunction(function=start),
    ])
