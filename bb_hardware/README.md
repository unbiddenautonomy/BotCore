# bb_hardware

ros2_control hardware plugins: base, arm with gripper, and lift.

The base plugin is written. The arm and lift plugins are still to come, so the mock robot runs every joint on `mock_components/GenericSystem`.

## Base: `Rmcs2303Base`

This plugin drives two Rhino RMCS-2303 drives that share one serial line. They speak Modbus ASCII, so the package has its own framing (`modbus_ascii`: colon, hex, LRC, CR LF). Each drive runs in its digital speed mode.

- **Register map.** This comes from Rhino's own Arduino library and is listed in `rmcs2303.hpp`: 2 for control (run, stop and brake in either direction), 14 for the speed setpoint, 20 and 21 for the 32-bit encoder count, and 24 for measured speed. The phase 2 bench check confirms it, along with the poll rate and whether both drives can share one line.
- **Threading.** At 9600 baud a transaction takes about 35 ms. A worker thread therefore does all the serial traffic, and `read()` and `write()` only swap values with it. Wheel velocity comes from the change in encoder count.
- **Failing safe.**
  - The wheels get zero speed when `write()` has not run for `command_timeout` (0.15 s).
  - Both wheels brake on deactivate.
  - `read()` returns ERROR after `max_failures` failed transactions in a row.
  - Activation fails unless both drives answer.
  - The safety controller's relays are still the real stop.
- **Settings.** These are under `base_drive` in `bb_description/config/robot.yaml`, and the description passes them as hardware parameters when `mock:=false`: port, baud, slave ids, which wheel is reversed, speed units per rad/s, encoder counts per wheel turn, and timeouts. Most of them are placeholders until the bench check.
- **Tests.** `test/fake_bus.hpp` makes a pseudo-terminal that answers like the drives. The tests use it to check the framing, the direction and speed writes, positions in radians, the zero on a missed command, the brake on deactivate, and the error on a silent drive.

| Plugin | Name in robot.yaml | Joints | Fails as |
|---|---|---|---|
| Base | `bb_hardware/Rmcs2303Base` | `left_wheel_joint`, `right_wheel_joint`, velocity command | Zero velocity after 100 to 200 ms without a command; error flag to diagnostics |
| Arm and gripper | `bb_hardware/FeetechArm` | `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`, position command | Holds position on timeout; reports load as coarse effort |
| Lift | `bb_hardware/CarriageLift` | `lift_joint`, position command | Homes on the bottom switch; a stall or a switch hit out of place stops it and reports FAULT |

A plugin is done when `mock:=false` in `bb_description` loads it and the controllers in `bb_bringup/config/controllers.yaml` run unchanged.
