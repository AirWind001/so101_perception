# SO-101 pick and place

[MoveIt SRDF home and virtual controller tests](src/my_moveit_config/SRDF_HOME.md#exercise-the-full-controller-on-virtual-motors)

> **Current follower**  Start with [live MoveIt planning](src/my_moveit_config/SRDF_HOME.md). Use the calibrated stable sit. The older hardware examples below use different poses and commands.

ROS 2 Jazzy · Gazebo Harmonic · Jetson Orin Nano

One cycle picks up a **25 mm cube** directly ahead of the shoulder, lifts it **45 mm**,
pans **30° clockwise** as seen from above, lowers it to the same tabletop, opens the jaw
and folds into a seated pose. Both targets use the same C++ trajectory. Each launch runs one cycle at
most. The default hardware launch only reads the motors.

| Target | Launch file | C++ implementation |
| --- | --- | --- |
| Gazebo | `sim.launch.py` | `sim_pick_place.cpp` runs inside the Gazebo server |
| SO-101 follower | `real.launch.py` | `real_pick_place.cpp` and `feetech.cpp` run on Linux |
| Both | | `motion.cpp` implements the path and inverse kinematics |

The package is `src/so101_pick_place`. Its `package.xml` declares `ament_cmake` as both build
tool and build type. The actual [SO-101 follower URDF and 13 STL meshes](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101)
are included in `urdf/`. See `NOTICE` for provenance. The description uses the newer
mid-range zero calibration, without a camera. No model downloads, MoveIt, LeRobot Python
installation, external motor SDK or running robot driver are needed.

## Seated home and keyboard controls

**Use a physical emergency stop or power cutoff for danger.** A keyboard, the
Linux scheduler, ROS, USB and the servos can all fail or introduce delay. The
software controls below require a responsive process, working serial link and
powered motors. Never test the stop by putting a hand or obstruction in the path.

| SO-101 joint | Degrees | Radians |
| --- | ---: | ---: |
| Shoulder pan | 0 | 0.0000 |
| Shoulder lift | −90 | −1.5708 |
| Elbow flex | +85 | +1.4835 |
| Wrist flex | +50 | +0.8727 |
| Wrist roll | 0 | 0.0000 |
| Empty gripper | −10 | −0.1745 |

I used the [manufacturer's folded follower photo](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/media/SO101_Follower.webp)
as a posture reference and chose the angles using this model's geometry. The
elbow folds back at **positive** angles. Shoulder and elbow travel stop short
of the limits. The empty gripper uses the URDF closed endpoint, which maps to
the calibrated minimum with the standard zero trim. Never drive past that stop.

This is a commanded parking pose. It leaves about 38 mm between the model's
gripper and the table. The arm can fall or shift when torque is removed.
The pose has no mechanical latch. Actual clearance depends on calibration,
printed parts, cables, attachments and the table. Support the arm before release.

### Apply the changed files

Stop the previous program and back up your local edits. In your existing
`pick_place_ws`, use the path above each file to find its location. Compare
the changes with your local version before copying. Use spaces for indentation
and LF line endings. If you use the complete files as supplied, you can verify
them from the workspace root with

```bash
sha256sum --check --quiet SHA256SUMS
```

This checks the full workspace, including unchanged files. Local edits also
cause checksum differences. Review any differences before you proceed.
Rebuild using section 2 or rebuild your Docker image using section 5.

## 1. Check the Jetson operating system

```bash
. /etc/os-release
echo "$PRETTY_NAME  $(uname -m)"
```

**Ubuntu 24.04 with Jazzy** can use the native build below.
**JetPack 6 with Ubuntu 22.04** can use the [container instructions](#5-jetpack-6-container)
for an Ubuntu 24.04 user space. Check the OS actually running on your Jetson.

## 2. Native Jazzy build

If needed, first [install ROS 2 Jazzy for Ubuntu 24.04](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
The commands below start at your workspace root. Use Bash.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y build-essential cmake python3-colcon-common-extensions \
  ros-jazzy-ros-base ros-jazzy-robot-state-publisher ros-jazzy-yaml-cpp-vendor \
  ros-jazzy-ros2launch ros-jazzy-sensor-msgs
```

For **both targets**, run

```bash
sudo apt install -y ros-jazzy-gz-sim-vendor ros-jazzy-gz-plugin-vendor \
  ros-jazzy-gz-tools-vendor ros-jazzy-ros-gz-bridge libqt5svg5
MAKEFLAGS="-j1 -l1" colcon build --executor sequential \
  --cmake-args -DBUILD_SIM=ON -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

For **hardware only**, skip the Gazebo installation and use

```bash
MAKEFLAGS="-j1 -l1" colcon build --executor sequential \
  --cmake-args -DBUILD_SIM=OFF -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

In each new terminal, source `/opt/ros/jazzy/setup.bash` and then `install/setup.bash`.
The single compiler job reduces peak memory use on the Jetson.

## 3. Gazebo

```bash
ros2 launch so101_pick_place sim.launch.py gui:=true paused:=false
```

The robot starts at the estimated natural rest, moves through home and finishes at home so you can inspect the cube. Close Gazebo or use
Ctrl+C. Relaunch to reset the scene. Use `paused:=true` to start with the play button.
For a headless run with automatic exit, use

```bash
ros2 launch so101_pick_place sim.launch.py gui:=false paused:=false auto_exit:=true
```

Look for `[SO101] PASS` and the measured peak height and final coordinates. The simulated
cycle takes about 54 seconds of simulation time. Automatic exit occurs after 60 simulated
seconds. The ROS bridge publishes `/clock` and `/joint_states`. Inspect the latter from
a second sourced terminal with `ros2 topic echo /joint_states sensor_msgs/msg/JointState --once`.

**Simulation assumptions.** The launch converts the included URDF with `gz sdf`, fixes the
base to the tabletop and resolves mesh paths locally. Gazebo's DART physics engine moves
the arm using joint velocity control. A 10 g dynamic cube rests on a collidable tabletop.
The simulation uses a temporary fixed joint for the pinch when the measured jaw angle is
within 1° and the cube center is within 4 mm of the grasp point. It releases the constraint
at placement. The simulation omits robot collision meshes, so it cannot validate finger
friction, self-collisions, table strikes, payload limits or physical servo performance.
The installed URDF retains its collision geometry. The world file is a launch template.

## 4. Real SO-101

### Set up the table

Secure the follower on a flat surface. The arm base and cube must sit on the same level.
Use a lightweight, rigid 25 mm cube. Clear the full sweep,
including the elbow behind the base. Keep the power cutoff within
reach. The trajectory assumes an unobstructed table and no attached camera or tools.

Use the included **SO101-table-template.pdf** at actual size on A4 paper. Confirm the
50 mm bar with a ruler. Align the lower cross to the projected vertical shoulder shaft,
with the forward line pointing in the zero-pan direction. Transfer the two outlines to
the table and remove the paper. You can also use the distances below.

| Cube center | Forward from pan axis | Right from pan axis | Gazebo world x, y |
| --- | ---: | ---: | ---: |
| Pick | 200.0 mm | 0.0 mm | 238.84, 0.00 mm |
| Place | 173.2 mm | 100.0 mm | 212.04, −100.00 mm |

The axis is 38.8353 mm forward of the URDF base origin. Right is negative world Y.
The model's positive pan rotates about negative Z. The pickup cube should have its
edges parallel to the forward and sideways axes. Leave the place target empty.

### Connect and check

The driver expects the standard **SO-101 follower**, six Feetech STS3215 servos (model
777), 1,000,000 baud, position mode and a LeRobot follower calibration JSON. It checks
each ID, drive mode, homing offset and range before motion. It does not recalibrate
or write EEPROM. Standard IDs in order are 1 shoulder pan, 2 shoulder lift, 3 elbow
flex, 4 wrist flex, 5 wrist roll and 6 gripper. Inverted drive modes are rejected.

1. Close LeRobot, teleoperation and other serial programs. Connect USB and servo power.
   Check access with `ls -l /dev/ttyACM0` and `id -nG`. If required, add your login to
   `dialout` with `sudo usermod -aG dialout "$USER"`, then sign out and back in.
2. With torque disabled, let the arm settle at natural rest or support it near home. Leave the jaws empty. Never force an energized joint. Use a stable
   support clear of the swept path. Neutral and mid-cycle starts are blocked.
3. Select the calibration you already created on the Jetson. Find it with

```bash
find "$HOME/.cache/huggingface/lerobot/calibration/robots" -name '*.json'
```

If exactly one JSON is present across `so101_follower/` and `so_follower/` in that
directory, the native launch can find it automatically. Otherwise set the actual path.

```bash
CAL="$HOME/.cache/huggingface/lerobot/calibration/robots/so101_follower/YOUR_ID.json"
```

### Record and check a seated start

With the correct calibration, the empty arm seated and supported, and the motors
powered for feedback, run these separately. Omit the calibration argument when
using automatic discovery.

```bash
ros2 launch so101_pick_place real.launch.py calibration:="$CAL" mode:=capture
ros2 launch so101_pick_place real.launch.py calibration:="$CAL" mode:=check
```

For an ordinary near-home start, capture reads all six joints for half a second and replaces
`~/.config/so101/seated.txt` only after a stable reading (within 0.5 degrees).
Both commands leave torque and motor goals untouched. To change the reference
path pass `seated_file:=/absolute/path/seated.txt` on every launch. In Docker
use a persistent bind mount. Recapture after changing calibration or trim.

### Natural rest and commanded home

The two recorded resting positions in pan, lift, elbow, flex, roll and jaw order are
`2036 853 3092 2896 3004 2038` and `2037 853 3093 2859 2017 2269` ticks.
The read-only seated check requires matching motor calibration, steady readings
and the following bounds. Pan and roll stay within 12 and 100 degrees of encoder
center. Relative to the first rest, lift and elbow may vary 3 degrees, wrist flex
6 degrees, and the jaw may open 25 degrees. Only the diagnostic accepts the
observed closed-jaw reading of 2038, three ticks below the 2041 minimum.
For this follower, start with `mode:=check` at natural rest. No capture is needed.
A recognized rest must also pass the narrower departure checks before motion.
See [Why the SO-101 needed a manual lift](RESTING_POSE.md) for the readings,
the two-stage departure and the difference between recognition and preflight.

The [upstream shoulder lift joint](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101/so101_new_calib.urdf#L396-L402)
specifies +/-1.74533 radians (100 degrees). This is a model constraint. The
follower's EEPROM and calibration agree on 842 to 3240 ticks. Its passive
853 ticks sit inside that range. The software continues to enforce both
encoder and model limits for powered motion.

### Passive reference from the depth camera

The read-only check reports the original encoder conversion and a separate
rest estimate. The estimate applies only near the recorded poses. The camera fit uses side, diagonal and overhead depth
clouds registered to the visual STL surfaces and each view's tabletop plane.
Pan and jaw were poorly constrained, so the fit holds pan at the original
encoder conversion and the empty closed jaw at the URDF endpoint.

| Joint | Encoder degrees | Passive reference degrees |
| --- | ---: | ---: |
| Pan | -5.27 | -5.27 |
| Lift | -104.44 | -107.79 |
| Elbow | 96.31 | 90.28 |
| Wrist flex | 79.87 | 76.32 |
| Wrist roll | 84.09 | 88.40 |
| Jaw | -10.26 | -10.00 |

The second reference uses a shared wrist and jaw fit. Each fit pairs one
raised frame (296, 320 or 472) with the returned rest (640), using the
measured tick differences to constrain flex, roll and jaw. The median
estimates at 2598, 2017 and 2270 ticks are 51.25, 7.48 and 7.60 degrees
respectively. Across the three pairs, roll ranges from 6.68 to 8.59 degrees
and jaw from 7.37 to 8.20 degrees. The pairs share a frame and do not
provide independent validation of the motor zeros.

`reference_estimate` interpolates between these points and the first rest
for diagnostics and simulation. Outside that interval it continues with the
nominal encoder slope. It never writes servo offsets or changes powered goals.
The current open-jaw rest estimates are 73.21, 7.48 and 7.52 degrees for
flex, roll and jaw. Replay that pose in Gazebo with

```bash
ros2 launch so101_pick_place sim.launch.py home_back:=true gui:=false paused:=false auto_exit:=true
```

The arm folds before centering, checks the five home angles and an empty
jaw at -8 degrees, then reverses to the recorded open-jaw rest. The two-degree
margin avoids the simulated jaw sticking at its lower stop. Require the
`PASS: recorded rest to home and back` message. The Gazebo process can exit
normally even if a pose check fails. The default pick-and-place simulation
continues to use the original closed rest.

The rounded angles reproduce the fit with estimated tip clearance of 14.5 mm.
The local URDF and C++ allow shoulder lift down to -1.885 radians. From the
recognized open-jaw rest the driver folds first, then centers at home.
The camera estimate is for visualization and diagnostics only. The driver
uses measured encoder angles and retains the calibrated motor limits.

For starts outside the recorded rest window, lift, elbow and flex must all be within 3 degrees
of commanded home or a captured reference and within 8 degrees of home.
The same absolute pan and roll windows apply. Keep the jaw empty and in range.
Larger pan and roll changes are staged after the arm folds. Run and hover
go through the folded waypoint (lift -60, elbow +60, wrist flex +15 degrees).
Planned elbow flex stays positive, including during recovery.

The default port is `/dev/ttyACM0`. Override it with `port:=/dev/ttyACM1` if needed.
The check prints actual joint angles and planned targets. Proceed only when the measured
pose agrees with the arm and you see `Read-only checks passed`. A mismatch can indicate
a different calibration convention, motor order or follower file.

### First movement and stop test

Run each step separately in a focused, interactive Linux terminal. Use a local
keyboard for the physical test. The driver opens `/dev/tty` directly because
ROS launch redirects standard input. Motion modes require a foreground
controlling terminal. Avoid running other programs that read the same terminal.
With Docker, keep `-it`. An SSH disconnect or losing terminal focus can prevent
key delivery. Keep the physical cutoff accessible and the entire workspace clear.

Begin with the read-only check above. Then, with **no cube or payload** and
the arm supported in the seated position, use the dedicated parking command.

```bash
ros2 launch so101_pick_place real.launch.py calibration:="$CAL" mode:=home
```

After a three-second countdown the program sets the current position, enables
torque and waits two seconds. Move clear. Home only adjusts to the seat.
Motor position, torque status, temperature, goal
registers and tracking are checked. The node publishes measured `/joint_states`.

| Control | Result |
| --- | --- |
| **Space** | Aborts the cycle without Enter. Before arming, cancels startup. During motion, requests a measured-position hold with torque on. |
| **H** or **h** | Only after the **HOLD** prompt, confirms the route is clear and requests a slow return. Will never resume the task. |
| **Space again** | Stops a return in progress. Wait for a new prompt and check again before pressing H. |
| **Ctrl+C** | Ends the program without requesting a return or disabling torque. The last servo target may still be active. |

Test Space during the empty motion. Wait for **HOLD** and visually confirm that
motion stopped. The prompt requires at least 0.6 seconds of steady readings.
Releasing Space does not restart motion. H sent with Space or before the prompt
does not queue a return. If the arm is obstructed, unstable, damaged or a block
is slipping, **do not press H**. Do not reach into an energized arm.

Once you confirm with H, a low working pose first lifts at constant radius and
pitch before the arm pans back. The return uses the raised waypoint and folds
slowly. A stop in the parking segment follows its own route. Recovery limits
the planned joint speed to about 12°/s and checks the sampled path against the
model and calibrated ranges. These checks cannot detect obstacles. If an object
might be held, the return keeps the jaw command instead of closing further or
opening it. The jaw can remain partly open at home. No sensor verifies the load.
Before pressing H, make sure the object and arm can clear the whole route.

On a fault, such as a bad servo response or excessive tracking error, the program
stops issuing targets and exits. It cannot guarantee a hold when communication
has failed. It never automatically returns after a fault. After exit, H has no
effect. Never restart from mid-path. Secure the arm and resolve the fault first.

### Hover and pick

```bash
ros2 launch so101_pick_place real.launch.py calibration:="$CAL" mode:=hover
```

The empty jaw opens at the raised waypoint. It stays open above both targets
with 30 mm extra clearance, then closes at the raised waypoint before sitting.
Verify the direction and clearance without a cube. Test Space and H above
the empty pickup area. If you need a full-height check, use an empty run first.

After the test, mark the pickup position and place the cube while the workspace
is safe. Start with the gripper empty. Keep clear and run

```bash
ros2 launch so101_pick_place real.launch.py calibration:="$CAL" mode:=run
```

Allow about 66 seconds at default speed plus countdown, settling and serial
delays. Verify the placement visually. After completion, interruption or a fault,
servos may keep holding the last goal. Keep the arm supervised. Support it and
any load before switching off torque. Use the separate release command only
when the previous process has exited and the arm is stationary and supported.

```bash
ros2 launch so101_pick_place real.launch.py calibration:="$CAL" mode:=release
```

### Calibrate the last few millimetres

The driver follows LeRobot's degree convention for the five arm joints. Zero is the
midpoint of each calibrated range and 4095 encoder counts represent 360°. The servos
already apply their homing offsets. The gripper uses its calibrated minimum as the
URDF closed stop (−10°). The mesh geometry predicts contact at about 7.26° for a 25 mm
cube. The hardware goal of 5.5° allows light preload. The software caps the gripper
torque register at 250/1000 or the existing lower value. This is a register limit. It does not indicate
the actual finger force. The volatile cap may persist until power cycling.

Print tolerances and servo zero errors can move the fingers several millimetres. The
nominal fingertip clearance at pickup is about 4 mm. Make small changes and repeat the
hover check. To edit without rebuilding, pass a copy of the config on each launch.

```bash
cp src/so101_pick_place/config/real.yaml my_arm.yaml
ros2 launch so101_pick_place real.launch.py calibration:="$CAL" \
  config:="$PWD/my_arm.yaml" mode:=check
```

- `speed` scales timing from 0.2 to 1.0. The default is 0.65.
- `height_trim_mm` adjusts both low poses by up to ±3 mm. Positive lifts the fingers.
- `grip_deg` ranges from 3 to 10°. Smaller values close further. Avoid stalling the jaw.
- `zero_trim_deg` adjusts each encoder zero by up to ±5°. Positive values add motor
  ticks to the command. Verify direction and use sub-degree steps. Keep YAML values
  as decimals. Do not use trims to compensate for a different calibration convention.

## 5. JetPack 6 container

Use this route on a Jetson running Ubuntu 22.04 with Docker. Run from the extracted
workspace. The image selects the host architecture. The default container offers both
hardware and CPU-only headless simulation. A native Jazzy desktop is convenient for the GUI.

```bash
docker build -t so101-jazzy .
docker run --rm -it so101-jazzy ros2 launch so101_pick_place sim.launch.py \
  gui:=false paused:=false auto_exit:=true
```

For a smaller hardware-only image, build with
`docker build --build-arg BUILD_SIM=OFF -t so101-jazzy .` instead.
Set `CAL` to your existing file as above. The following command exposes only the required
USB device and a read-only copy of the file to the container.

```bash
docker run --rm -it --device=/dev/ttyACM0 \
  --mount "type=bind,src=$CAL,dst=/calibration.json,readonly" \
  so101-jazzy ros2 launch so101_pick_place real.launch.py \
  calibration:=/calibration.json mode:=check
```

Repeat that command with the appropriate mode after each physical check in section 4.
Use `mode:=release` with the arm supported at the end. No privileged container is required.

## 6. Tests and troubleshooting

After a native build with testing enabled, run the offline tests from the workspace root.

```bash
ctest --test-dir build/so101_pick_place --output-on-failure
```

The tests check trajectories, forward kinematics from the bundled URDF, mesh file
sizes and serial communication through a pseudo-terminal. They never open a physical
serial port. The serial tests also emulate the keyboard, a second abort during recovery and fault handling. Allow about two minutes.

| Symptom | Action |
| --- | --- |
| Missing Gazebo plugin | Build with `-DBUILD_SIM=ON` and source the correct overlay. |
| Slow graphics on the Jetson | Use `gui:=false paused:=false auto_exit:=true` or use a Jazzy desktop for simulation. |
| No valid motor reply | Check power, USB port, permissions, exclusive serial access and baud rate. |
| Model or calibration mismatch | Check the actual follower JSON and motor configuration. Do not bypass the check. |
| Tracking, torque or temperature fault | Stop, support the arm and inspect power, load, clearance and temperature before retrying. |
| Cube slips or fingers touch the table | Recheck the shaft reference, cube size, joint zeroes and tabletop height before adjusting grip. |

The software was exercised in an x86-64 Ubuntu 24.04 Jazzy environment with Gazebo
Harmonic and an emulated serial bus. The Jetson, your individual calibration and physical
grasp require local validation.

<!-- Test comment added at the user's request. -->
