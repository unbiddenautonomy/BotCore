# bb_hardware

ros2_control hardware plugins: base, arm with gripper, and lift.

Empty for now. The mock robot runs every joint on `mock_components/GenericSystem`.

| Plugin | Name in robot.yaml | Joints | Fails as |
|---|---|---|---|
| Base | `bb_hardware/Rmcs2303Base` | `left_wheel_joint`, `right_wheel_joint`, velocity command | Zero velocity after 100 to 200 ms without a command; error flag to diagnostics |
| Arm and gripper | `bb_hardware/FeetechArm` | `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`, position command | Holds position on timeout; reports load as coarse effort |
| Lift | `bb_hardware/CarriageLift` | `lift_joint`, position command | Homes on the bottom switch; a stall or a switch hit out of place stops it and reports FAULT |

A plugin is done when `mock:=false` in `bb_description` loads it and the controllers in `bb_bringup/config/controllers.yaml` run unchanged.
