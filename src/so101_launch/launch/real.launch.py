"""Run the SO-101 follower, defaulting to a strictly read-only check."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def finish(event, context):
    if event.returncode and not context.is_shutdown:
        if LaunchConfiguration("mode").perform(context) in ("check_home", "check", "cycle_check"):
            raise RuntimeError("Read-only check failed. See the driver diagnostic. No motor commands sent.")
        raise RuntimeError(
            "Driver stopped. See the preceding diagnostic. Powered modes may retain torque."
        )
    return [Shutdown(reason="Hardware program finished")]


def start(context, share):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    import os
    raw = arg("calibration") or os.getenv("SO101_CALIBRATION_FILE", "")
    if raw:
        calibration = Path(raw).expanduser()
    else:
        directory = Path.home() / ".cache/huggingface/lerobot/calibration/robots"
        matches = sorted(
            {
                path.resolve()
                for folder in ("so101_follower", "so_follower")
                for path in (directory / folder).glob("*.json")
            }
        )
        if len(matches) != 1:
            raise RuntimeError("Specify calibration:=/absolute/path/to/your_follower.json")
        calibration = matches[0]
    if not calibration.is_file():
        raise RuntimeError(f"Missing calibration file {calibration}")
    print(f"Using follower calibration {calibration}", flush=True)
    robot = (
        (Path(get_package_share_directory("so101_description")) / "urdf/so101_new_calib.urdf")
        .read_text()
        .replace('filename="assets/', 'filename="package://so101_description/urdf/assets/')
    )
    robot = robot.replace(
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
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            remappings=[("joint_states", "calibrated_joint_states")],
            parameters=[{"robot_description": ParameterValue(robot, value_type=str)}],
        ),
        Node(
            package="so101_manipulation",
            executable="real_pick_place",
            parameters=[
                arg("config"),
                {
                    "mode": ParameterValue(arg("mode"), value_type=str),
                    "calibration": ParameterValue(str(calibration), value_type=str),
                    "seated_file": ParameterValue(arg("seated_file"), value_type=str),
                    "port": ParameterValue(arg("port"), value_type=str),
                },
            ],
            output="screen",
            on_exit=finish,
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory("so101_manipulation"))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="check",
                choices=["cycle_check", "cycle", "check", "capture", "home", "check_home", "hover", "run", "release"],
            ),
            DeclareLaunchArgument("calibration", default_value=""),
            DeclareLaunchArgument(
                "seated_file", default_value=str(Path.home() / ".config/so101/seated.txt")
            ),
            DeclareLaunchArgument("port", default_value="/dev/ttyACM0"),
            DeclareLaunchArgument("config", default_value=str(share / "config/real.yaml")),
            OpaqueFunction(function=start, args=[share]),
        ]
    )
