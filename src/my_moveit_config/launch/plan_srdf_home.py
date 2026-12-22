"""Plan and preview SRDF home or verify execution through the selected controller."""
import sys
import time
from math import radians, degrees
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory as share
from moveit_msgs.msg import CollisionObject, JointConstraint, Constraints
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetStateValidity
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

GROUP = 'ur_manipulator'
ROOT = Path(share('my_moveit_config'))
NAMES = ['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper']


def current(node):
    from rclpy.qos import qos_profile_sensor_data
    frames = []
    def cb(msg):
        if set(msg.name) == set(NAMES) and len(msg.position) == 6:
            frames.append(dict(zip(msg.name, msg.position)))
    sub = node.create_subscription(JointState, '/joint_states', cb, qos_profile_sensor_data)
    until = time.monotonic() + 35
    while len(frames) < 10 and time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.2)
    node.destroy_subscription(sub)
    if len(frames) < 10 or any(abs(a[n]-frames[-1][n]) > .0035 for a in frames for n in NAMES):
        raise RuntimeError('Missing or unstable actual joint states')
    return frames[-1]


def execute_home(node, trajectory, start, goal, virtual):
    from rclpy.action import ActionClient
    from moveit_msgs.action import ExecuteTrajectory
    from control_msgs.action import FollowJointTrajectory
    controller = ActionClient(node, FollowJointTrajectory, '/ur_manipulator_controller/follow_joint_trajectory')
    client = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
    if not controller.wait_for_server(timeout_sec=15) or not client.wait_for_server(timeout_sec=15):
        raise RuntimeError('No active trajectory controller or MoveIt action server')
    if not virtual:
        print('Physical arm. Clear the arm and jaws. Keep the cutoff within reach. Torque stays on.')
        if input('Type HOME to execute this verified path, or press Enter to cancel: ') != 'HOME':
            return
    now = current(node)
    if any(abs(now[n] - start[n]) > .0035 for n in NAMES):
        raise RuntimeError('Start changed after planning')
    request = ExecuteTrajectory.Goal()
    request.trajectory = trajectory
    request.controller_names = ["ur_manipulator_controller"]
    result = client.send_goal_async(request)
    rclpy.spin_until_future_complete(node, result, timeout_sec=5)
    if not result.done() or not result.result().accepted:
        raise RuntimeError('Execution request failed')
    handle = result.result()
    future = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, future, timeout_sec=25)
        if not future.done() or future.result().result.error_code.val != 1:
            raise RuntimeError('Execution failed or timed out')
    finally:
        if not future.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=2)
    final = current(node)
    expected = dict(goal, gripper=start['gripper'])
    mismatches = [
        f'{n}: measured {degrees(final[n]):.3f} deg, target {degrees(target):.3f} deg, '
        f'error {degrees(final[n]-target):+.3f} deg'
        for n,target in expected.items() if abs(final[n]-target) > .015
    ]
    if mismatches:
        raise RuntimeError('Controller finished but feedback exceeds 0.859 deg tolerance. '
                           + ' | '.join(mismatches) + '. Do not repeat the command.')
    print('HOME ACTION VERIFIED', {k:round(degrees(v),3) for k,v in final.items()}, flush=True)


def main(mode):
    node = rclpy.create_node('srdf_home_preview')
    pub = node.create_publisher(JointState, '/srdf_preview/states', 5)
    def call(service, name, req):
        client = node.create_client(service, name)
        if not client.wait_for_service(timeout_sec=35):
            raise RuntimeError('Unavailable service ' + name)
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30)
        if not future.done():
            raise RuntimeError('Service timed out ' + name)
        return future.result()

    # Recorded 2015/864/3048/2861/2048/2044, with camera offsets applied.
    measured = [.310, -107.399, 90.417, 76.136, .044, -9.473]
    controlled = mode in ('virtual_controller','physical_controller')
    if controlled:
        import os
        domain = '83' if mode == 'virtual_controller' else '84'
        if os.getenv('ROS_DOMAIN_ID') != domain:
            raise RuntimeError('Incorrect controller domain')
        live = current(node)
        measured = [degrees(live[n]) for n in NAMES]
    start = measured.copy()
    if mode == 'example':
        start[2] -= 1.
        start[3] -= 4.
        print('HYPOTHETICAL START. Elbow -1 deg and wrist -4 deg from snapshot.')
    elif not controlled and mode != 'measured':
        raise ValueError(mode)
    positions = dict(zip(NAMES, map(radians, start)))
    def display(p):
        msg = JointState(name=NAMES, position=[p[n] for n in NAMES])
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
    srdf = ET.parse(ROOT/'config/so101_new_calib.srdf')
    state = srdf.find(f'group_state[@name="home"][@group="{GROUP}"]')
    goal = {j.attrib['name']:float(j.attrib['value']) for j in state.findall('joint')}
    if set(goal) != set(NAMES[:5]):
        raise ValueError('Unexpected SRDF home joints')
    print('SRDF home radians', goal)
    scene = ApplyPlanningScene.Request()
    scene.scene.is_diff = True
    scene.scene.robot_state.is_diff = True
    table = CollisionObject(id='table')
    table.header.frame_id = 'base_link'
    table.pose.orientation.w = 1.
    table.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.5,1.5,.05])]
    center = Pose()
    center.orientation.w = 1.
    center.position.z = -.0275
    table.primitive_poses = [center]
    scene.scene.world.collision_objects = [table]
    if not call(ApplyPlanningScene,'/apply_planning_scene',scene).success:
        raise RuntimeError('Table rejected')

    def valid(p):
        check = GetStateValidity.Request()
        check.robot_state.joint_state = JointState(name=NAMES, position=list(p.values()))
        result = call(GetStateValidity,'/check_state_validity',check)
        if not result.valid:
            print('BLOCKED',sorted(set((c.contact_body_1,c.contact_body_2)
                                        for c in result.contacts)))
        return result.valid

    display(positions)
    if not valid(dict(positions, **goal)):
        raise RuntimeError('SRDF home invalid')
    print('SRDF home endpoint valid')
    if mode == 'example':
        print('Checking original recorded start separately')
        valid(dict(zip(NAMES, map(radians, measured))))
        print('Checking simulated start only')
    if not valid(positions):
        if controlled:
            raise RuntimeError('Start collision. No command sent.')
        print('Start invalid. No plan requested. Original meshes retained.')
        while rclpy.ok():
            display(positions)
            time.sleep(.1)
        return
    req = GetMotionPlan.Request()
    plan = req.motion_plan_request
    plan.pipeline_id = 'pilz_industrial_motion_planner'
    plan.planner_id = 'PTP'
    plan.group_name = GROUP
    plan.workspace_parameters.header.frame_id = 'base_link'
    plan.workspace_parameters.min_corner.x = -0.75
    plan.workspace_parameters.min_corner.y = -0.75
    plan.workspace_parameters.min_corner.z = -0.06
    plan.workspace_parameters.max_corner.x = 0.75
    plan.workspace_parameters.max_corner.y = 0.75
    plan.workspace_parameters.max_corner.z = 0.75
    plan.allowed_planning_time = 10.
    plan.num_planning_attempts = 1
    plan.max_velocity_scaling_factor = .015
    plan.max_acceleration_scaling_factor = .2
    plan.start_state.joint_state = JointState(name=NAMES, position=list(positions.values()))
    plan.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=n,position=a,tolerance_above=.0001,
                        tolerance_below=.0001,weight=1.) for n,a in goal.items()])]
    result = call(GetMotionPlan,'/plan_kinematic_path',req).motion_plan_response
    if result.error_code.val != 1:
        raise RuntimeError('MoveIt planning failed ' + str(result.error_code.val))
    traj = result.trajectory.joint_trajectory
    if set(traj.joint_names) != set(goal) or not traj.points:
        raise RuntimeError('Missing arm trajectory')
    points = [(pt.time_from_start.sec+pt.time_from_start.nanosec*1e-9,
               dict(positions, **dict(zip(traj.joint_names,pt.positions)))) for pt in traj.points]
    for n in goal:
        if abs(points[0][1][n]-positions[n]) > .0001 or abs(points[-1][1][n]-goal[n]) > .0001:
            raise RuntimeError('Unexpected endpoint ' + n)
        if any(not min(positions[n],goal[n])-.0001 <= p[n] <= max(positions[n],goal[n])+.0001
               for _,p in points):
            raise RuntimeError('Joint overshoot ' + n)
    print('PLAN VERIFIED',len(points),'points',round(points[-1][0],3),'seconds')
    if controlled:
        return execute_home(node, result.trajectory, positions, goal, mode == 'virtual_controller')
    while rclpy.ok():
        for _ in range(20):
            display(positions)
            time.sleep(.1)
        begin = time.monotonic()
        for t,p in points:
            time.sleep(max(0,begin+t-time.monotonic()))
            display(p)
        print('Reached SRDF home in simulation', [round(degrees(points[-1][1][n]),3) for n in NAMES])
        time.sleep(2)


if __name__ == '__main__':
    rclpy.init(args=[])
    try:
        main(sys.argv[1])
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
