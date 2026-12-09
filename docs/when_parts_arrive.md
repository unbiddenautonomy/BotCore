# When parts arrive

The software runs today on stand-ins for every part. This page says how to swap each real part in, which tools check it, and which placeholder values each part settles.

## Bring up one real part at a time

`bb_bringup/launch/bringup.launch.py` takes one switch per part. Every switch defaults to the stand-in, so `mock_robot.launch.py` is the same file with nothing real.

| Switch | Stand-in | Real |
|---|---|---|
| `base:=` | `mock_components/GenericSystem` | `bb_hardware/Rmcs2303Base` (written) |
| `arm:=` | `mock_components/GenericSystem` | `bb_hardware/FeetechArm` (not written) |
| `lift:=` | `mock_components/GenericSystem` | `bb_hardware/CarriageLift` (not written) |
| `lidar:=` | `sim`: `home_sim` casts scans in a simulated home | `real`: the RPLIDAR C1 through `sllidar_ros2`, cut to the arc the chassis leaves clear |
| `safety:=` | `mock_safety_bridge`, always RUN unless told | `bb_safety`'s safety bridge, which also brings the range sensors (not written) |

The plugin names come from `hardware:` in `bb_description/config/robot.yaml`. A real part whose driver is not built stops the launch before anything moves, with a message that names it.

Some useful mixes:

```bash
# The base on blocks, wheels off the floor, driving in the simulated home.
ros2 launch bb_bringup bringup.launch.py base:=real
# The lidar on the bench, nothing moving: check the scan in RViz.
ros2 launch bb_bringup bringup.launch.py lidar:=real
# The base on the floor with its lidar: what the bench tools below want.
ros2 launch bb_bringup bringup.launch.py base:=real lidar:=real control:=auto
```

With `lidar:=real` and `safety:=mock`, nothing publishes the range sensors, so the collision monitor holds the base still. Until the safety bridge exists, use a copy of robot.yaml with `capabilities.has_upper_rangers: false` and pass it as `robot_yaml:=`. The hardware e-stop still cuts the motor relays either way.

## Bench tools for the base (`bb_bench`)

Both tools drive through the robot's own command chain in auto mode, so the collision monitor still guards the base. CI runs both on the mock robot in `bb_sim/homes/bench_floor.yaml`, with wheels that over-read distance by 2 % and turns by 4 % and slip, and a lidar with 1 cm of noise (`.github/workflows/sim-bench.yml`).

**`ros2 run bb_bench calibrate_odometry --trials 3 --report cal.json`**

- **Space:** clear floor with 1.3 m free ahead of the base, room to turn, and the floor behind clear too, because the lidar cannot see behind the base.
- **What it drives:** forward 1 m, half a turn in two quarters, back 1 m, and half a turn back, three times, stopping between moves.
- **How it measures:** scan matching (point-to-line ICP) measures each move to a few millimetres.
- **What it prints:**
  - `wheel_radius` and `wheel_track` to put in robot.yaml;
  - the lidar's yaw on its mount and its distance from the turning point, to check `lidar_x` and the mounting;
  - each trial's ratios. A wide spread means it is worth running more trials.
- **What CI proves:** the injected errors come back to within 1 % for distance and 0.5 % for turns. With no slip, the offline tests get within 0.2 %.

**`ros2 run bb_bench base_checks --report checks.json`**

- **Space:** the robot faces a wall 1.5 to 4 m away, with room to turn.

| Check | Pass mark |
|---|---|
| Turn limit: asks for twice `base_max_turn` each way | Reaches 90 % of the cap and stays within 5 % above it |
| Speed limit: asks for twice `base_max_speed` | The same marks |
| Silence: commands stop mid-drive | At rest within 0.75 s: the arbiter counts a skill command for 0.25 s, then 0.5 s from zero as for an open hand |
| Safety stop: the safety state goes to a stop while commands carry on | At rest within 0.5 s of the bridge's first stop message |
| Obstacle stop: drives at the wall | The footprint stops 3 to 15 cm from it, then backs off 0.3 m |

For the safety stop, the simulator sets the mock bridge's state. On the robot the tool asks a person to press the e-stop and to reset it afterwards. That needs the real safety bridge, because the stop is timed from its message. Until then, run with `--estop skip`.

## Every placeholder, and what settles it

| Value (robot.yaml unless named) | Now | Settled by | Needs |
|---|---|---|---|
| `base_drive.baud`, `left_slave_id`, `right_slave_id` | 9600, 7, 8 | The drives' own settings. The plugin refuses to activate unless both drives answer | Drives |
| `base_drive.left_reversed`, `right_reversed` | false, true | Wheels off the floor with `base:=real`: a forward command turns both wheels forward | Drives, motors |
| `base_drive.speed_units_per_rad_s` | 9.5493 (rpm) | `base_checks` speed and turn limits. A wrong scale makes the wheels miss or overshoot the cap | Drives, motors |
| `base_drive.counts_per_rev` | 2000 | `calibrate_odometry`. Any error lands in the distance ratio, so fix this first if the ratio is far from 1 | Encoders |
| `geometry.wheel_radius` (not marked) and `geometry.wheel_track` | 0.05, 0.40 | `calibrate_odometry` | Base, lidar |
| `lidar_driver.serial_port` | /dev/ttyUSB1 | A udev rule for each USB device | Lidar, drives |
| `lidar_driver.inverted` | false | `calibrate_odometry`: a mirrored scan turns the wrong way | Lidar on the base |
| `geometry.lidar_x`; the lidar's yaw on its mount (the URDF assumes 0) | 0.24 | `calibrate_odometry`: lidar offset and lidar yaw | Lidar on the base |
| `geometry.lidar_height` | 0.15 | Tape measure. It only sets the simulated scan height and which furniture counts as above the lidar | Lidar mounted |
| `geometry.lidar_fov_deg` | 240 | Look at the raw scan (`/scan_raw`): where the chassis shows up. The real lidar's scan is cut to this arc | Lidar on the base |
| `limits.base_max_turn` | 0.6 rad/s | A choice. `base_checks` confirms the base reaches it | Base |
| `geometry.mast_x`, `head_camera_height`, `head_camera_pitch` | 0.15, 1.25, 0.6 | Tape measure; the camera pitch by its image of a floor tag | Mast, camera |
| `geometry.arm_base_min_height` | 0.23 | Tape measure, carriage at the bottom | Lift |
| `rangers.x`, `rangers.first_row_height` | 0.20, 0.32 | Tape measure. `bb_description`'s test checks the grid still has no gap | Range sensors |
| `limits.lift_max_speed` | 0.01 m/s | The lift plugin's bench test | Lift |
| `height_presets.table` | 0.45 | Arm reach test at a real table | Lift, arm |
| `limits.arm_max_joint_speed`; all of `bb_moveit_config/config/joint_limits.yaml` | 0.5 rad/s | Arm bench test (phase 6) | Arm |
| `bb_bringup/config/controllers.yaml` gripper `max_effort` | 1.0 | When the Feetech plugin reads load | Arm |
| `gripper.max_opening`, `finger_length`, `finger_thickness`, `finger_width`, `palm` | From the SO-101 model | Calipers on the printed gripper. The grasp rule and the pick plans use them | Gripper |
| `gripper.payload` | 0.25 kg | Weights at full reach (phase 6 gate) | Arm |
| `calibration.table_height`, `load_cell_scale`, `servo_offsets` | 0.70, 1.0, zeros | Table: tape measure. Load cell: a known weight. Servo offsets: the SO-101 calibration routine | Tray, arm |
| `bb_sim/homes/bedroom_suite.yaml` bathroom east wall and door; door hinges, handles and drawer travel in `bedroom_suite_items.yaml` | GUESS | Measuring the bathroom and the doors | Nothing |

Three things are not written yet and wait on their parts: the arm and lift plugins, the safety bridge (with the range sensors behind it), and a way to mark furniture above the lidar, such as a table top, on a saved map. Nav2 now plans and steers on the saved map and the lidar only, with the range sensors acting through the collision monitor, so on the robot that marking is what keeps routes out from under tables.
