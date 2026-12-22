"""Exercise the RViz MoveGroup action on the isolated virtual controller only."""
import os
import time
import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data
from pathlib import Path
import sys

if os.environ.get('ROS_DOMAIN_ID') != '83' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
    raise RuntimeError("Virtual domain only")
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'launch'))
from checked_ptp import TARGET
rclpy.init()
node = rclpy.create_node('test_virtual_rviz')
client = ActionClient(node,MoveGroup,'/move_action')
assert client.wait_for_server(timeout_sec=30.)
samples = []
sub = node.create_subscription(JointState,'/joint_states',lambda m:samples.append(m),qos_profile_sensor_data)
while len(samples)<50:
    rclpy.spin_once(node,timeout_sec=.5)
def call(f):
    rclpy.spin_until_future_complete(node,f,timeout_sec=30.)
    assert f.done()
    return f.result()

case = os.environ.get('SO101_TEST_CASE')
cycles = {'five':5,'rviz':2}.get(case,1)
if case in ('rviz','delay'):
    # Require the real RViz plugin to be connected before driving MoveGroup.
    deadline = time.monotonic()+45
    while time.monotonic()<deadline:
        if any(n.startswith('rviz') for n in node.get_node_names()):
            break
        rclpy.spin_once(node,timeout_sec=.1)
    else:
        raise RuntimeError("RViz failed to start")
    time.sleep(6)
for step,name in enumerate(('home','sit')*cycles):
    print('Cycle',step//2+1,'of',cycles,name,flush=True)
    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = 'ur_manipulator'
    req.pipeline_id = 'pilz_industrial_motion_planner'
    req.start_state.is_diff = True
    req.allowed_planning_time = 5.
    req.num_planning_attempts = 10
    req.max_velocity_scaling_factor = .1
    req.max_acceleration_scaling_factor = .1
    req.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=n,position=a,tolerance_above=.0001,tolerance_below=.0001,weight=1.)
        for n,a in TARGET[name].items()])]
    goal.planning_options.plan_only=False
    goal.planning_options.planning_scene_diff.is_diff=True
    goal.planning_options.planning_scene_diff.robot_state.is_diff=True
    handle = call(client.send_goal_async(goal))
    assert handle.accepted
    result = call(handle.get_result_async()).result
    print(name,result.error_code.val,len(result.planned_trajectory.joint_trajectory.points),flush=True)
    if os.environ.get('SO101_TEST_CASE')=='lag' and name=='home':
        assert result.error_code.val!=1
    else:
        assert result.error_code.val==1
    time.sleep(.5)
print("RVIZ ROUNDTRIP VERIFIED",flush=True)
rclpy.shutdown()
