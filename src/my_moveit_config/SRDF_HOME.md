# Live planning with the SO-101

The two core packages build independently of the optional cycle application. For a fresh workspace use

```bash
cd ~/pick_place_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select my_moveit_config so101_hardware
source install/setup.bash
```

The MoveIt package owns the calibrated model, collision geometry, PTP adapter, launch files and trajectory checks. The hardware package owns the ros2_control interface, Feetech communication, joint offsets, transport and guarded return and release.

To exercise two home and sit pairs on virtual servos, run the following in a graphical Jetson terminal. RViz opens and the test drives the MoveGroup action automatically on domain 83. No physical port is opened.

```bash
python3 -B src/my_moveit_config/test/controller_bus.py rviz
```

## Live read-only view

```bash
cd ~/pick_place_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch my_moveit_config real_moveit.launch.py
```

In RViz select **ur_manipulator**, **Current State**, then **home** or **sit** and **Plan**. This mode reads the real arm and disables execution. The scene includes the modeled table. It does not detect people or other objects. Close RViz and wait for shutdown before opening the motor port in another process.

## RViz Plan & Execute on the follower

Close the passive viewer first. Begin with torque off in the adjusted sit, empty jaws, the path clear and the power cutoff within reach. In the sourced Jetson terminal run

```bash
ros2 launch my_moveit_config real_moveit.launch.py execute:=true
```

Wait for preflight and controller activation. Keep **ur_manipulator** and **<current>**. Choose **home**, preview with **Plan**, then use **Plan & Execute**. Check the measured result and wait for the arm to settle. Select **<current>** again and **sit** as the goal, preview and repeat. The blank planner selection defaults to Pilz PTP. Keep Cartesian Path unchecked. The launcher caps velocity scaling at 0.01 and acceleration scaling at 0.1. The gripper stays fixed.

The checked action verifies the whole path before forwarding to the joint trajectory controller. It preserves the PTP timing and uses the previous commanded endpoint as the reference for a return under load. The hardware checks the measured tracking error and collision geometry. An endpoint error over 0.859 degrees reports failure even if the controller completed its commands. Inspect the feedback before requesting another move. An interrupted move can leave the arm holding mid-path. Do not release there or force a restart.

Closing RViz does not release torque. After a verified stable return to sit, close RViz, wait for shutdown, then use

```bash
ros2 launch my_moveit_config real_moveit.launch.py mode:=release execute:=true
```

### Starting window and motor feedback

RViz execution, terminal home and the pick-and-place cycle use one seated-start rule in `src/so101_hardware/src/feetech.cpp`. Read **Position** in `check_motors`. The limits below are encoder ticks for the current calibration.

| Joint | Start condition |
| --- | --- |
| shoulder_lift | 926 through 1100 inclusive |
| elbow_flex | At least 2531, the elbow angle at home |
| shoulder_pan, wrist_flex, wrist_roll | No extra seated window |
| gripper | 2040 through 2048, closed |

The shoulder starts below the home goal of 1574 ticks so the controller can use lift to track progress. The driver reports all seated-window violations together in ticks. Calibrated motor and URDF travel limits, passive torque, stability, and collision checks apply independently. The measured start and path must clear the model, including the table. A passing tick check alone cannot verify clearance. Check the whole swept area before starting, especially with pan or roll away from center. The return still targets the original calibrated sit. For a terminal return or release, all five arm goals must match their expected encoder ticks exactly. The driver reads and preserves the held gripper goal within four ticks of 2044. It checks the torque and goal registers again before taking over. Release still requires stable seated feedback.

A complete reply with the correct header, motor ID, length and zero status but a bad checksum gets one fresh read within the original 60 ms deadline. A second failure or another checksum error within the next 100 clean reads stops the request. Malformed frames, timeouts and motor status faults also stop it. The driver never retries a motor write. A failed torque confirmation can leave torque on.

The following tests use a disposable virtual serial port and the MoveGroup action in domain 83. They do not open the real device.

```bash
# Five alternating home and sit pairs in one MoveGroup session, jaw held at 2045.
python3 -B src/my_moveit_config/test/controller_bus.py five
for test in low high former below edge above far_wrist contact; do
  python3 -B src/my_moveit_config/test/controller_bus.py "$test" || break
done
for test in jaw_check jaw_return jaw_release wrong_release jaw_open jaw_off jaw_wrong_arm; do
  python3 -B src/my_moveit_config/test/controller_bus.py "$test" || break
done
python3 -B src/my_moveit_config/test/controller_bus.py shuttle
python3 -B src/my_moveit_config/test/controller_bus.py lag
for test in reboot far_wrist bad_checksum bad_status bad_frame partial burst; do
  python3 -B src/my_moveit_config/test/controller_bus.py "$test" || break
done
```

## Recovery from the recorded interrupted trajectory

This special mode only accepts held goals [2013,1295,2726,2619,2047,2045] with feedback close to [2014,1296,2747,2627,2047,2045]. It cannot resume a different hold or enable torque. Keep power on, stop the failed controller, clear the arm and empty jaws, and keep the physical cutoff within reach.

Run `ros2 launch my_moveit_config real_moveit.launch.py mode:=recover` to check both paths against the collision model without writing. Only after the interrupted hold is verified and the physical path is clear, run `ros2 launch my_moveit_config real_moveit.launch.py mode:=recover execute:=true`. Wait for seated confirmation and verify that the arm is supported before running `ros2 launch my_moveit_config real_moveit.launch.py mode:=release execute:=true`. Stop at any error. Never release torque while elevated.

The motion guard uses elapsed time between updates to account for variable feedback latency, with a 0.6° per-step cap. It rejects feedback acquisition at 80 ms or longer and cycles over 100 ms. An aborted trajectory may leave torque on.

## Terminal return from commanded home

Stop the physical home controller after its motion finishes. Keep the powered arm clear and the physical cutoff within reach. Verify the held goals and check the path first.

```bash
ros2 launch my_moveit_config real_moveit.launch.py mode:=sit
```

Proceed only if the check succeeds and the path is clear.

```bash
ros2 launch my_moveit_config real_moveit.launch.py mode:=sit execute:=true
```

Wait for the seated confirmation and verify the arm is supported before running the separate release command above. If any step fails, stop and inspect the diagnostic.

## Optional cycle application

Only `mode:=run` looks up a `so101_cycle_provider` in the ROS package index. With no provider, this mode exits before opening any motor port. The other modes work with only the two core packages installed.

## Other launch modes

The only arm presets are the original SRDF home and the stable adjusted sitting pose. The old tightly folded rest is different. Use these arguments with the launcher above.

| Arguments | Behavior |
| --- | --- |
| mode:=run | Check the entire sit-to-sit pick and place without writes. |
| mode:=run execute:=true | Run the direct pick-and-place driver after preflight. Only tested on virtual motors for this cycle. |
| mode:=home execute:=true | Start the home controller. Use the client below in a second terminal. |
| mode:=sit | Check return from torque-on commanded home. |
| mode:=sit execute:=true | Return to sit with the guarded direct driver and keep torque on. |
| mode:=release execute:=true | Require stable seated feedback and matching sit goals before disabling torque. |

For powered operation clear the arm and jaws and stay at the physical cutoff. Do not hold the arm during execution. For home only, run this in a second sourced terminal with the controller active.

```bash
export ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 "$(ros2 pkg prefix --share my_moveit_config)/launch/plan_srdf_home.py" physical_controller
```

Confirm only after reviewing the plan. Stop the home launcher before starting the separate return. Check the seated result before requesting release. A failed endpoint check can leave torque on. The first physical home reached approximately 47.25 degrees on the elbow against 44.98 requested. The client now reports joint errors and retains the original tolerance.

# Preview the SRDF home with MoveIt

From a desktop terminal on the Jetson run

```bash
cd ~/pick_place_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch my_moveit_config srdf_home.launch.py start:=example
```

This is a simulation in ROS domain 79. Run one instance at a time. Close RViz before
changing modes. The default start:=measured checks the static seated snapshot,
not a live reading. If MoveIt rejects it, the display stays at the start.
The example subtracts 1 degree of elbow flex and 4 degrees of wrist flex in
simulation only. It does not plan a transition to that example pose.

The script reads the five joint values from the home group state in
config/so101_new_calib.srdf. The gripper stays at its measured angle.
It uses the Pilz PTP service with solution validation and the original collision
meshes plus a modeled table. No live scene sensing, motor port, action client
or hardware controller is used. RViz displays the returned joint states, then
resets to the example. Do not use the older real.launch.py mode:=home for this
goal. That driver still targets folded_home.

The snapshot is specific to the recorded ticks [2015,864,3048,2861,2048,2044]
and offsets [+6.2,-2.3,-6.55,-2.15,0,0] degrees. Repeat validation after any
pose or calibration change. At this snapshot both shoulder contacts remain
unresolved. Temporary collision mesh tests did not establish physical clearance.
The installed move_group can report a segmentation fault on shutdown after
the preview. Check for other running instances before restarting.

## Exercise the full controller on virtual motors

From the Jetson workspace, run each case separately. These tests create a
pseudo-terminal and never point the controller at a physical serial device.
Keep ROS domain 83 free of other nodes. The tests use the local follower JSON
and the shared offsets for this specific calibration.

```bash
cd ~/pick_place_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 src/my_moveit_config/test/controller_bus.py clear
python3 src/my_moveit_config/test/controller_bus.py contact
python3 src/my_moveit_config/test/controller_bus.py fault
```

The clear fixture uses lift 941, elbow 2977 and wrist 2750 ticks. It emulates immediate position tracking. It cannot establish real
clearance, load, gravity, servo timing or stopping behavior. The trajectory
comes from the Pilz planner. MoveIt ExecuteTrajectory sends it to the
ur_manipulator_controller FollowJointTrajectory action. The restored
ros2_controllers.yaml supplies the controller types and MoveIt's separate
moveit_controllers.yaml maps the action. The arm-only launch never spawns
a gripper controller. The bus holds the recorded jaw position.

The contact test uses a simulated collision inside the lift window and requires zero writes.
The fault test injects a lost torque bit after 15 goals and requires no more
goals. Jazzy may report unavailable command interfaces during fault teardown.
Logs are under log/controller-*.log.

## Physical commissioning status

The read-only mirror remains the default hardware configuration. An explicit
command mode in controlled_home.launch.py loads the HomeTransport plugin on
ROS domain 84. It checks the initial feedback, stored limits and the original
MoveIt collision model before starting controllers. It permits only the
five-axis straight joint segment to the current SRDF home. The independent
backend endpoint guard must be reviewed if the SRDF changes.

The widened start window was tested with virtual motors. Never support the arm by hand during powered motion.
The command launch does not auto-send a physical trajectory. Treat any active
controller as capable of accepting commands from other nodes on that domain.
The bundled physical client requests local confirmation, which is not a
controller-wide interlock. Torque is enabled at the first position change,
and may remain enabled on shutdown or faults. Stopping commands is not an
emergency stop. There is no live obstacle sensing in this test.
