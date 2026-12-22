"""Validate the complete MoveIt path before passing it to ros2_control."""
from math import isfinite, degrees
from threading import Lock
from time import monotonic, sleep
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

ARM = ['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll']
PREFIX = '/ur_manipulator_controller/'
root = ET.parse(Path(get_package_share_directory('my_moveit_config'))/'config/so101_new_calib.srdf')
def pose(name):
    state = root.find(f"group_state[@group='ur_manipulator'][@name='{name}']")
    return {j.get('name'):float(j.get('value')) for j in state.findall('joint')}
TARGET = {k:pose(k) for k in ('sit','home')}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def prepare(path, live, held, destination):
    names = path.joint_names
    require(len(names)==5 and set(names)==set(ARM), 'Expected all five arm joints')
    require(len(path.points)>=2, 'Empty trajectory')
    start = dict(zip(names,path.points[0].positions))
    end = TARGET[destination]
    origin = held or live
    for n in ARM:
        require(abs(start[n]-live[n])<=.004, 'Stale start '+n)
        require(abs(origin[n]-live[n])<=.0524, 'Tracking error '+n)
        require(abs(path.points[-1].positions[names.index(n)]-end[n])<1e-5,
                'Only the opposite named endpoint is allowed')
    lift = 'shoulder_lift'
    span = end[lift]-start[lift]
    require(abs(span)>1e-6, 'Degenerate shoulder_lift span for PTP')
    last_t, last_u = 0., 0.
    for i, pt in enumerate(path.points):
        t = pt.time_from_start.sec+pt.time_from_start.nanosec*1e-9
        require(len(pt.positions)==5 and all(map(isfinite,pt.positions)), 'Invalid arm sample')
        u = (pt.positions[names.index(lift)]-start[lift])/span
        require(last_u-1e-8<=u<=1.0000001, 'Path reverses or overshoots')
        require((i==0 and t==0) or (i>0 and 0<t-last_t<=.15), 'Invalid sample time')
        for n,q in zip(names,pt.positions):
            require(abs(q-start[n]-u*(end[n]-start[n]))<.0002, 'Expected synchronized PTP')
            require(abs((end[n]-origin[n])*(u-last_u))<=.18*(t-last_t)+1e-7, 'Too fast')
        # Keep Pilz progress and timing. Start from the last commanded endpoint
        # so encoder lag under gravity does not cause a setpoint jump.
        pt.positions = [origin[n]+u*(end[n]-origin[n]) for n in names]
        pt.velocities, pt.accelerations, pt.effort = [], [], []
        last_t, last_u = t, u
    require(abs(last_u-1)<.00001, 'Incomplete path')
    return end


class Gate:
    def __init__(self,node):
        self.node = node
        self.busy = Lock()
        self.held = None
        self.state = None
        self.fault = False
        group = ReentrantCallbackGroup()
        self.sub = node.create_subscription(JointState,'/joint_states',self.update,qos_profile_sensor_data)
        self.client = ActionClient(node,Follow,PREFIX+'follow_joint_trajectory',callback_group=group)
        self.server = ActionServer(node,Follow,PREFIX+'checked_ptp',self.execute,
            goal_callback=self.accept, cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)

    def update(self,msg):
        q = dict(zip(msg.name,msg.position))
        if all(n in q and isfinite(q[n]) for n in ARM+['gripper']):
            self.state = monotonic(),q

    def accept(self,_):
        if self.fault or not self.busy.acquire(False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def feedback(self):
        require(self.state and monotonic()-self.state[0]<.2,'Missing fresh joint feedback')
        return self.state[1]

    def execute(self,h):
        sent = False
        try:
            dest = 'sit' if self.held is TARGET['home'] else 'home'
            require(self.client.wait_for_server(timeout_sec=2.),'Controller unavailable')
            path = h.request.trajectory
            live = self.feedback()
            end = prepare(path,live,self.held,dest)
            require(not h.is_cancel_requested,'Cancelled before motion')
            sent = True
            pending = self.client.send_goal_async(Follow.Goal(trajectory=path))
            while not pending.done():
                sleep(.01)
            inner = pending.result()
            require(inner.accepted,'Controller rejected path')
            future = inner.get_result_async()
            while not future.done():
                if h.is_cancel_requested:
                    inner.cancel_goal_async()
                    break
                sleep(.01)
            require(future.done() and future.result().status==4 and
                    future.result().result.error_code==0, 'Controller failed or cancelled')
            self.held = end
            sleep(.3)
            actual = self.feedback()
            errors = {n:round(degrees(actual[n]-end[n]),3) for n in ARM}
            self.node.get_logger().info(f'{dest} commanded. Feedback errors (degrees) {errors}')
            require(abs(actual['gripper']-live['gripper'])<.015,'Gripper moved')
            require(all(abs(actual[n]-end[n])<=.0524 for n in ARM),'Excessive tracking error')
            if any(abs(actual[n]-end[n])>.015 for n in ARM):
                sent = False  # known held endpoint, opposite checked move still available
                raise ValueError('Endpoint outside 0.859 degree tolerance. Inspect feedback.')
            h.succeed()
            return Follow.Result()
        except Exception as ex:
            self.fault = sent
            self.node.get_logger().error(str(ex))
            if h.is_cancel_requested:
                h.canceled()
            else:
                h.abort()
            return Follow.Result(error_code=-5 if sent or self.held else -1,error_string=str(ex))
        finally:
            self.busy.release()


if __name__=='__main__':
    rclpy.init()
    node = rclpy.create_node('checked_ptp')
    gate = Gate(node)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
