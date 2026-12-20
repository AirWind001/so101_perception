"""Gazebo owns ros2_control. No separate mock controller manager is started."""
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable, Shutdown)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def make_world(share, directory, description):
    robot = ET.fromstring(description)
    for mesh in robot.iter('mesh'):
        uri = mesh.attrib['filename']
        mesh.set('filename', (share / uri.removeprefix('package://my_moveit_config/')).as_uri())
    urdf = directory / 'arm.urdf'
    ET.ElementTree(robot).write(urdf, encoding='utf-8', xml_declaration=True)
    sdf = subprocess.check_output(['gz', 'sdf', '-p', str(urdf)])
    model = ET.fromstring(sdf).find('model')
    mount = ET.SubElement(model, 'joint', name='mount', type='fixed')
    ET.SubElement(mount, 'parent').text = 'world'
    ET.SubElement(mount, 'child').text = 'base_link'
    world = ET.parse(share / 'worlds/arm.sdf')
    world.find('world').append(model)
    output = directory / 'arm.sdf'
    world.write(output, encoding='utf-8', xml_declaration=True)
    return output


def launch_sim(context, temp):
    share = Path(get_package_share_directory('my_moveit_config'))
    cfg = (MoveItConfigsBuilder('so101_new_calib', package_name='my_moveit_config')
           .robot_description(file_path='config/so101_new_calib.urdf.xacro',
                              mappings={'gazebo': 'true', 'initial_positions_file':
                                        str(share / 'config/gazebo_positions.yaml')})
           .planning_pipelines(pipelines=['ompl'])
           .to_moveit_configs())
    world = make_world(share, Path(temp.name), cfg.robot_description['robot_description'])
    # Plan against the same fixed tabletop without duplicating it in Gazebo.
    description = ET.fromstring(cfg.robot_description['robot_description'])
    base = description.find("link[@name='base_link']")
    table = ET.parse(share / 'worlds/arm.sdf').find("world/model[@name='table']")
    surface = table.find('link/collision')
    ET.SubElement(surface, 'origin', xyz=' '.join(table.findtext('pose').split()[:3]))
    base.append(surface)
    cfg.robot_description['robot_description'] = ET.tostring(description, encoding='unicode')
    sim = {'use_sim_time': True}
    cmd = ['gz', 'sim', '-r', '-v', '2']
    if LaunchConfiguration('gui').perform(context) == 'false':
        cmd.append('-s')
    cmd.append(str(world))
    # Keep the controller plugin loaded until rclcpp releases its callbacks.
    # On Jazzy aarch64, unloading it first crashes move_group on shutdown.
    lib = Path(get_package_prefix('moveit_simple_controller_manager')) / 'lib'
    plugin = str(lib / 'libmoveit_simple_controller_manager.so')
    preload = os.pathsep.join(filter(None, [plugin, os.environ.get('LD_PRELOAD')]))
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[cfg.robot_description, sim]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'], parameters=[sim]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        ExecuteProcess(cmd=cmd, output='screen', on_exit=Shutdown(reason='Gazebo closed')),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', 'ur_manipulator_controller',
                        'gripper_controller', '--controller-manager-timeout', '90']),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             additional_env={'LD_PRELOAD': preload},
             parameters=[cfg.to_dict(), sim, {'trajectory_execution.allowed_execution_duration_scaling': 2.0,
                                              'publish_robot_description_semantic': True}]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', str(share / 'config/moveit.rviz')],
             parameters=[cfg.robot_description, cfg.robot_description_semantic,
                         cfg.robot_description_kinematics, cfg.planning_pipelines,
                         cfg.joint_limits, sim],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('domain_id', default_value='86'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('GZ_PARTITION', ['so101_moveit_', LaunchConfiguration('domain_id')]),
        OpaqueFunction(function=launch_sim, args=[tempfile.TemporaryDirectory(prefix='so101_gz_')]),
    ])
