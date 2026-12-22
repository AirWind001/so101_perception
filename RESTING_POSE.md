# Why the SO-101 needed a manual lift

> **Current follower**  Powered motion is blocked at natural rest. See the [shared calibration and read-only home check](src/so101_hardware/MIRROR.md#read-only-folded-home-check) before using any earlier instructions below.

The arm settles a little farther back under gravity than the original software
allowed. On this follower the shoulder reads **-104.44 degrees** while sitting.
The old software stopped at **-100 degrees**. Lifting the arm by hand moved it
back inside that boundary, which explains why the same command could then work.

**Rest** is where the unpowered arm settles. **Home** is the folded pose the
motors are asked to hold. These are different positions. The new start path
accepts the measured open-jaw rest and takes the arm to home before any task.
There is no need to raise it by hand for this start.

## Where the numbers come from

The [original SO-101 shoulder lift model](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101/so101_new_calib.urdf#L396-L402)
gives the joint a range of +/-1.74533 radians, about +/-100 degrees.
The C++ planner used the same range. The robot stores positions as integer
encoder counts called ticks. Its stored shoulder limits are 842 and 3240.
The software takes their midpoint, 2041, as zero. At rest the calculation is
`(853 - 2041) * 360 / 4095 = -104.44 degrees`.

The depth images put the shoulder near -107.79 degrees in the model. That is
an estimate of the physical angle from the shape of the arm. The encoder
angle depends on the chosen zero. A camera fit at two poses cannot establish
an exact correction across the whole range. We use the fit to visualize
rest in Gazebo and keep the original motor calibration for commands.

| Joint | Rest reading in ticks | Encoder degrees | Commanded home in degrees |
| --- | ---: | ---: | ---: |
| Shoulder pan | 2037 | -5.19 | 0 |
| Shoulder lift | 853 | -104.44 | -90 |
| Elbow | 3093 | 96.40 | 85 |
| Wrist flex | 2859 | 76.62 | 50 |
| Wrist roll | 2017 | -2.68 | 0 |
| Empty gripper | 2269 | 10.04 | -10 |

## Why the distinction matters

The old seated check recognized the pattern of six readings and returned
success before checking the trajectory. The motion program separately checked
the model limits and proximity to home. Even after changing the shoulder limit,
the wrist is about 27 degrees away from home, well outside the usual 8-degree
start allowance. Passing the first check alone could never solve both problems.

The shoulder is only 11 ticks above its configured minimum and the elbow is
only 3 ticks below its maximum. Those margins describe configured travel.
They do not measure the distance to a physical stop. Pretending the arm was
already at -100 degrees would introduce a 4.44-degree difference at startup.
A sudden correction or rotating the wrist near the table could bring a jaw
into contact with the surface. The measured tip gap was only about 15 mm.

## What changed on this Jetson

- The local URDF and C++ shoulder range now agree at about -108 to +100
  degrees. Only the lower shoulder boundary changed. Motor limits and
  stored offsets are unchanged.
- The driver recognizes this follower by its calibration and checks stability.
  For departure it requires shoulder lift 848-870, elbow 3075-3095 and
  wrist flex 2825-2896 ticks, along with the other seated checks. Pan can be
  within 12 degrees of center and roll within 100 degrees. The jaw must be
  empty and within its calibrated range and the recorded rest window.
- The driver checks the planned samples against the calibration. A powered
  start checks again after the countdown and plans from the latest reading.
  Movement during the final check cancels startup.
- First the shoulder, elbow and wrist flex move toward -90, 85 and 50 degrees
  at up to 8 degrees per second. Pan, roll and jaw hold their starting angles.
  Then pan and roll center and the empty jaw closes at up to 12 degrees per
  second. Home stops there. Hover and run continue through a folded waypoint.
  The hardware never requests a return to the deep passive rest.

## How to tell whether this start is accepted

From the built Jetson workspace with ROS sourced, run this read-only check.

```bash
ros2 launch so101_pick_place real.launch.py mode:=check
```

Look for **leave natural rest**, **center at home** and finally
**Read-only checks passed**. Seeing only **Natural rest recognized** or
**Diagnostic only** is insufficient. The first closed-jaw recording was
2038 ticks, three below the configured minimum of 2041. That reading can
still be identified for diagnosis but cannot be used to enable torque.
If it recurs, check the jaw endpoint and calibration before powered use.

The open-jaw readings above passed on the connected robot without writing
goals or enabling torque. The mock motor test exercises startup and rejects
a shifted pose. Gazebo verified the recorded rest to home and back with a
simulated jaw target of -8 degrees to avoid sticking at its stop. That reverse
trip is simulation only. Physical clearance under load and real powered
tracking still need a supervised test. See [first movement and stop test](README.md#first-movement-and-stop-test).
