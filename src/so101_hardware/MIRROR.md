# SO-101 read-only RViz mirror

Run from a desktop terminal on the Jetson with servo torque off and no other
program using the serial port. The camera is optional once fitted.

```bash
cd /home/airwind/pick_place_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch so101_hardware mirror.launch.py
```

Stop with Ctrl+C. For the original encoder display use the same terminal after
the first launch exits.

```bash
ros2 launch so101_hardware mirror.launch.py corrected:=false
```

To inspect the angles in radians, open another terminal, source both setup files,
and run these while the mirror is active.

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /mirror/joint_states --once
```

The broadcaster preserves raw /joint_states. A separate node adds
+6.20 degrees to shoulder_pan, -2.30 to shoulder_lift, -6.55 to elbow_flex
and -2.15 to wrist_flex for /mirror/joint_states.
The mirror's robot_state_publisher uses that topic for TF. The changes also
affect consumers of that TF tree. Run this visualization separately from
motion planning or control. The motion driver publishes corrected feedback on
/calibrated_joint_states separately. If the joint calibration file changes, use
corrected:=false until the offsets are measured again.

## Read-only folded home check

Stop the mirror first. Launch the live planning view and select **home** then **Plan**.

```bash
ros2 launch my_moveit_config real_moveit.launch.py
```

This mode reads the follower and disables execution. The model includes the tabletop but cannot detect other objects.

## Offline RViz preview

```bash
ros2 launch my_moveit_config srdf_home.launch.py start:=example
```

This preview uses a hypothetical start without opening a motor port.

## Current fit

The overhead pan estimate was +6.2 degrees. From the 640 x 480 side
stream, three tags (0, 1, 3) were decoded after upsampling. Eight mounting
features were used to refine lift and elbow. The wrist housing edges gave
corrections between -2.07 and -2.20 degrees after refinement. Upsampling
adds no optical resolution. These are seated estimates, not full-travel
measurements. Remeasure the camera TF after moving the camera.

## Earlier validation before recalibration

The 94 mm print reference and 60 mm black squares were used. A fresh capture
matched all five tag centers within 0.3 pixels of the calibrated view. Six
manually identified mounting features on the two links gave 9.48 pixels RMS
projection error with the encoder readings and 3.81 pixels with the corrections
using the same camera transform. A depth-only fit was sensitive to base
alignment. The offsets are estimates from the image features, with camera
alignment uncertainty. Independent side-image fits using the table normals
gave approximately (-2.39, -6.25) degrees sitting and (-2.29, -6.45) degrees
at table contact. The raised wrist and the jaw were excluded.

On the recorded folded pose, sampled CAD sections at 0.5 mm intervals outside
a 25 mm radius around the elbow showed overlap in 112 sections at 96.659 degrees
and zero at 90.259 degrees. This checks the observed display issue only.
The wrist at its raised endpoint was flagged outside calibrated travel by
check_motors. That reading is left untouched.

The local test evidence is in log/arm-verify. Open rviz-comparison.png for the
two RViz renders. The controller manager may log a statistics publisher error
during shutdown. Both final launches exited with code zero.

## Rebuilding after source edits

```bash
cd /home/airwind/pick_place_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select my_moveit_config so101_hardware
source install/setup.bash
```

## Wrist and camera registration

The four joint offsets and the follower identity checks live in
`config/joint_offsets.json`. The `offset_deg` fields are additive angles.
The other fields identify the encoder calibration and are never written to
the motors. The launch file verifies those fields and passes the offsets to
`mirror_positions.py`. The mirror bus preserves raw readings.
The motion driver's `load_calibration` in `src/feetech.cpp` resolves the same
installed file via the ROS package index. It stores each correction in the
Motor structure in `feetech.hpp`. Feedback adds the correction and goals
subtract it before conversion to ticks. Keep zero_trim_deg at zero.

### If the camera moves

Leave the board centered against the fixed base, on the same tabletop.
The geometry is specific to the 94 mm reference line and 60 mm black squares.
Stop the previous camera TF publisher with Ctrl+C. Do not run two publishers
for camera_link. Source ROS and this workspace in each terminal as above.

Start the RealSense driver in terminal one, unless it is already running.

```bash
ros2 launch realsense2_camera rs_launch.py rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=640x480x30
```

Keep at least three non-collinear tags in view, ideally all five. Hold the
camera still. In terminal two run the measurement and wait for Saved.

```bash
ros2 run so101_hardware camera_tf.py --measure
```

It uses 12 color frames and the camera intrinsics. The driver supplies the
optical-to-link relationship. The result is saved in
`~/.config/so101/camera_tf.json`. A failed measurement leaves the previous
file intact, which is stale if the camera moved. Only publish after success.

```bash
ros2 run so101_hardware camera_tf.py
```

Leave this running. On future restarts with the same placement, skip
--measure. The tags can be occluded after registration. To check from
another terminal, run either command and stop it with Ctrl+C.

```bash
ros2 run tf2_ros tf2_echo base_link camera_link
ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
```

The RViz mirror works without these camera commands. Camera registration
does not change any joint offset. Restart consumers that retain an obsolete
static transform if needed.
