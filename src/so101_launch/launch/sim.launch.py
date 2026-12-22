"""Assemble the Harmonic world from the installed SO-101 URDF at launch."""

from pathlib import Path
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def make_world(share, directory, home_back=False):
    description = share / "urdf/so101_new_calib.urdf"
    source = ET.parse(description).getroot()
    ros_urdf = ET.tostring(source, encoding="unicode").replace(
        'filename="assets/', 'filename="package://so101_description/urdf/assets/'
    )
    ros_urdf = ros_urdf.replace(
        "</robot>",
        """
  <link name="world"/>
  <joint name="table_mount" type="fixed">
    <parent link="world"/>
    <child link="base_link"/>
    <origin xyz="0 0 0.0024" rpy="0 0 0"/>
  </joint>
</robot>""",
    )
    world = ET.parse(share / "worlds/table.sdf")
    scene = world.find("world")
    scene.remove(scene.find("include"))
    if home_back:
        plugin = scene.find("plugin[@name='so101::PickPlace']")
        ET.SubElement(plugin, "home_back").text = "true"

    # Resolve absolute mesh URIs before libsdformat processes the URDF.
    for mesh in source.iter("mesh"):
        mesh_path = mesh.get("filename").removeprefix("package://so101_description/")
        mesh.set("filename", (Path(get_package_share_directory("so101_description")) / mesh_path).as_uri())
    # The pinch uses a detachable joint. Omit the CAD collision meshes in
    # this simulation so convex hulls cannot eject the cube on approach.
    for link in source.findall("link"):
        for collision in link.findall("collision"):
            link.remove(collision)
    local = directory / "so101.urdf"
    ET.ElementTree(source).write(local, encoding="utf-8", xml_declaration=True)
    data = subprocess.check_output(["gz", "sdf", "-p", str(local)])
    model = ET.fromstring(data).find("model")
    model.set("name", "so101")
    # libsdformat may omit URDF named materials during conversion.
    colors = {m.get("name"): m.find("color").get("rgba") for m in source.findall("material")}
    for link in model.findall("link"):
        original = source.find(f"link[@name='{link.get('name')}']")
        for visual, part in zip(link.findall("visual"), original.findall("visual")):
            color = colors[part.find("material").get("name")]
            old = visual.find("material")
            if old is not None:
                visual.remove(old)
            material = ET.SubElement(visual, "material")
            for field in ("ambient", "diffuse"):
                ET.SubElement(material, field).text = color
    ET.SubElement(model, "pose").text = "0 0 0.0024 0 0 0"
    mount = ET.SubElement(model, "joint", name="mount", type="fixed")
    ET.SubElement(mount, "parent").text = "world"
    ET.SubElement(mount, "child").text = "base_link"
    states = ET.SubElement(
        model,
        "plugin",
        filename="gz-sim-joint-state-publisher-system",
        name="gz::sim::systems::JointStatePublisher",
    )
    ET.SubElement(states, "topic").text = "/joint_states"
    for joint in source.findall("joint"):
        if joint.get("type") == "revolute":
            ET.SubElement(states, "joint_name").text = joint.get("name")
    scene.append(model)
    output = directory / "pick_place.sdf"
    ET.indent(world, space="  ")
    world.write(output, encoding="utf-8", xml_declaration=True)
    return output, ros_urdf


def start(context, temp):
    package = "so101_manipulation"
    share = Path(get_package_share_directory(package))
    library = Path(get_package_prefix(package)) / "lib" / package
    if not (library / "libsim_pick_place.so").is_file():
        raise RuntimeError("Build with -DBUILD_SIM=ON to enable Gazebo")
    home_back = LaunchConfiguration("home_back").perform(context) == "true"
    world, robot = make_world(share, Path(temp.name), home_back)
    plugins = os.pathsep.join(
        filter(None, [str(library), os.getenv("GZ_SIM_SYSTEM_PLUGIN_PATH")])
    )
    cmd = ["gz", "sim", "-v", "2"]
    if LaunchConfiguration("gui").perform(context) == "false":
        cmd += ["-s"]
    if LaunchConfiguration("paused").perform(context) == "false":
        cmd += ["-r"]
    if LaunchConfiguration("auto_exit").perform(context) == "true":
        cmd += ["--iterations", "17500" if home_back else "30000"]
    cmd += [str(world)]
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {
                    "use_sim_time": True,
                    "robot_description": ParameterValue(robot, value_type=str),
                }
            ],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
            ],
        ),
        ExecuteProcess(
            cmd=cmd,
            output="screen",
            additional_env={"GZ_SIM_SYSTEM_PLUGIN_PATH": plugins},
            on_exit=Shutdown(reason="Gazebo exited"),
        ),
    ]


def generate_launch_description():
    folder = tempfile.TemporaryDirectory(prefix="so101_")
    return LaunchDescription(
        [
            DeclareLaunchArgument("home_back", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("gui", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("paused", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument(
                "auto_exit", default_value="false", choices=["true", "false"]
            ),
            OpaqueFunction(function=start, args=[folder]),
        ]
    )
