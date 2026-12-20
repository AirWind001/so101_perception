# SO-101 with Gazebo Harmonic and MoveIt on ROS 2 Jazzy

Run these commands in a graphical terminal on the Jetson. This package contains
its own URDF, meshes, planning configuration and tabletop world. It uses
Gazebo simulated joints only. No USB or physical robot is required.

## Build after changes

```bash
cd /home/airwind/pick_place_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/my_moveit_config --packages-select my_moveit_config
```

## Launch the simulation

```bash
cd /home/airwind/pick_place_ws
source /opt/ros/jazzy/setup.bash
source install/my_moveit_config/share/my_moveit_config/package.bash
ros2 launch my_moveit_config gazebo_moveit.launch.py
```

This single command runs Gazebo, the controller spawner, the simulation clock
bridge, the transform publishers, MoveIt and RViz. Start it on its own.
The existing demo.launch.py uses mock joints and is a separate alternative.

1. Wait for Gazebo to be playing and for all three controllers to activate.
2. In RViz open MotionPlanning and select the **ur_manipulator** planning group.
3. Use **Current State** for the start and **ready** for the goal.
4. Click **Plan & Execute**. Watch the physical model in Gazebo and the
   current robot state in RViz. **Plan** alone shows only the planned path.
5. Choose **folded_home** and repeat to return. The original **home** and
   **sit** presets are unchanged. For the jaw select **gripper** and use
   the Joints tab to set a goal, for example 0.24 radians.

The table is included in the planning model. There is no depth camera or
OctoMap sensor in this world. A missing 3D sensor plugin message during
startup does not prevent joint planning. The arm has five joints. If a
six-axis pose goal is unreachable, try the named goals or joint sliders.

## Diagnostics

Append `gui:=false rviz:=false` for a headless launch. The default domain
is 86 with local discovery and a separate Gazebo partition. To inspect
this simulation from another terminal, source the same environment and run

```bash
export ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=so101_moveit_86
ros2 control list_controllers
ros2 topic echo /joint_states sensor_msgs/msg/JointState --once
gz model -m so101_new_calib -l gripper_link
```

Expect joint_state_broadcaster, ur_manipulator_controller and gripper_controller
to be active. Gazebo owns the only controller manager. The arm and gripper
controllers accept FollowJointTrajectory actions. No separate mock manager
or joint state bridge is needed. Use Ctrl+C in the launch terminal to stop.
