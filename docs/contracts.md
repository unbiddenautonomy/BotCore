# Contracts

The readable summary of how components talk. The interface files in `bb_interfaces` are the authority, and the [architecture doc](https://claude.ai/artifact/KBD4Jiy87sFhAoquB28CtH) explains the reasons.

## Rules

- A component knows topic, service and action names and types, and nothing else. No package imports another stage's code.
- SI units, REP 103 axes, REP 105 frames: `map` → `odom` → `base_link`. Fixed frames: `lidar_link`, `head_camera_link`, `wrist_camera_link`, `tray_link`, `tcp`, and `ranger_r<row>c<col>_link`.
- Each stage owns a namespace: `/sense`, `/perceive`, `/plan`, `/act`, `/safety`, `/hmi`. Standard drivers keep their usual names: `/scan`, `/imu`, `/odom`, `/joint_states`.
- Every action and service result starts with `uint8 code` and `string detail`. `code` is a `SkillCode` constant.
- Every skill's feedback is `string phase` and `float32 progress`.
- Adding a field is allowed. Renaming or removing one means a new type name, such as `Pick2`.
- A type whose only server is a stub is a draft and may still change. It freezes when its first real server lands.
- Sensor streams use best-effort QoS.

## Topics

| Topic | Type | Publisher | Notes |
|---|---|---|---|
| `/safety/state` | `bb_interfaces/SafetyState` | safety bridge | A zeroed message, or 0.25 s of silence, reads as a stop. `bb_testing/mock_safety_bridge` on the mock robot |
| `/safety/motion_enable` | `std_msgs/Bool` | supervisor | 20 Hz. Silence for 0.2 s reads as false |
| `/safety/heartbeat` | `std_msgs/Empty` | supervisor | Sent only while the control loop runs on time |
| `/plan/mode` | `bb_interfaces/Mode` | supervisor | Latched |
| `/hmi/teleop` | `bb_interfaces/TeleopIntent` | hand input adapter | 50 Hz. Silence for 0.1 s reads as hold false |
| `/hmi/say` | `std_msgs/String` | any | Served by the HMI hub |
| `/hmi/heard` | `bb_interfaces/Heard` | voice pipeline, phone page | What a person said or typed, for language to goal. The stop word never comes here |
| `/sense/tray` | `bb_interfaces/TrayState` | safety bridge | |
| `/sense/battery` | `sensor_msgs/BatteryState` | safety bridge | |
| `/sense/rangers/r<row>c<col>` | `sensor_msgs/Range` | safety bridge | Row 0 is lowest, column 0 is leftmost |
| `/sense/{head,wrist}_camera/color/image_raw` | `sensor_msgs/Image` | camera drivers | Plus `camera_info`; `depth` and `points` only when fitted |
| `/perceive/people` | `vision_msgs/Detection3DArray` | people detector | No data means assume a person is near |
| `/perceive/objects` | `vision_msgs/Detection3DArray` | world memory | Last-seen objects |
| `/perceive/range_memory` | `sensor_msgs/PointCloud2` | range memory (`bb_skills`) | What the range sensors have seen, in `odom`, for the collision monitor. Silent while any ranger is silent |
| `/act/collision_state` | `nav2_msgs/CollisionMonitorState` | collision monitor | Which zone acts, for logs and the HMI |

## Base command chain

Each topic has exactly one publisher. All are `geometry_msgs/TwistStamped`. CI checks the last two.

| Topic | Publisher | Subscriber |
|---|---|---|
| `/act/cmd_vel/teleop` | teleop mapper | motion arbiter |
| `/act/cmd_vel/skill` | skill servers | motion arbiter |
| `/act/cmd_vel/nav` | Nav2 | motion arbiter |
| `/act/cmd_vel/arbitrated` | motion arbiter | collision monitor |
| `/act/cmd_vel/safe` | collision monitor | drive controller |

## Actions and services

| Name | Type | Served by | Stub answers |
|---|---|---|---|
| `/act/go_to_place` | `GoToPlace` | `bb_skills` | Real. UNSUPPORTED when Nav2 is not running |
| `/act/stow` | `Stow` | `bb_skills` | Real: `arm_skills` |
| `/act/set_height` | `SetHeight` | `bb_skills` | Real: `arm_skills` |
| `/act/perform` | `Perform` | `bb_skills` | Real: `arm_skills` |
| `/act/pick` | `Pick` | `bb_skills` | UNSUPPORTED |
| `/act/place` | `Place` | `bb_skills` | UNSUPPORTED |
| `/act/tray_transfer` | `TrayTransfer` | `bb_skills` | UNSUPPORTED |
| `/act/give` | `Give` | `bb_skills` | UNSUPPORTED |
| `/act/operate_fixture` | `OperateFixture` | `bb_skills` | UNSUPPORTED |
| `/act/wipe` | `Wipe` | `bb_skills` | UNSUPPORTED |
| `/perceive/find_objects` | `FindObjects` | `bb_perception` | UNSUPPORTED |
| `/perceive/plan_grasps` | `PlanGrasps` | `bb_perception` | UNSUPPORTED |
| `/perceive/get_place` | `GetPlace` (srv) | `bb_perception` | Real: place memory, from a places file |
| `/perceive/get_fixture` | `GetFixture` (srv) | `bb_perception` | NOT_FOUND |
| `/perceive/save_fixture` | `SaveFixture` (srv) | `bb_perception` | UNSUPPORTED |
| `/safety/declare_contact` | `DeclareContact` (srv) | `bb_safety` | UNSUPPORTED |
| `/hmi/ask_user` | `AskUser` | `bb_hmi`; in autonomous mode Bhidu's language to goal | UNSUPPORTED |
| `/plan/run_task` | `RunTask` | `bhidu_executive` (Bhidu repository) | UNSUPPORTED |
| `/plan/set_control_mode` | `SetControlMode` (srv) | `bb_safety` | Real: the supervisor |

Arm motion uses the standard `FollowJointTrajectory` action on `arm_controller` and `lift_controller`. The gripper uses `control_msgs/ParallelGripperCommand` on `/gripper_controller/gripper_cmd`.

Nothing switches controllers. MoveIt, the skills and MoveIt Servo (on `/arm_controller/joint_trajectory`) all use the same trajectory controllers. A soft hold is cancelling the running `FollowJointTrajectory` goal, after which the controller holds where it is.

`Perform` plays a routine from `routines` in `robot.yaml` (a dance, a wave, a namaste, or show, which holds what the hand has up while a person is asked about it): arm poses, turns of the base on the spot on `/act/cmd_vel/skill`, and pauses, from stow and back to stow. An unknown routine returns NOT_FOUND, a body with no arm UNSUPPORTED, and a turn held up by the collision monitor BLOCKED.

Living-area chores (docs/living_area_chores.md) use these skills. A wall switch is a fixture of type switch with a button handle: `OperateFixture` with `MOTION_PRESS` pushes it once, and a rocker toggles, so the caller tracks whether a light is on. `Place` with the name of an open container (a dustbin, a sink) lets go of the held thing over its opening. `Wipe` wipes a patch with the held cloth: on a table from a parked base, on the floor by driving slowly with the wheels either side of the patch; it returns the share covered.

A launch file that runs one of these servers itself (Bhidu serves `/hmi/ask_user` from language to goal, because it hears the answers) passes its name in `real_servers` to `mock_robot.launch.py`, so the stub stays off.

`SetHeight` takes a preset name from `height_presets` in `robot.yaml` (lift joint positions) or `height_m`, the height of the bottom of the arm base plate above the floor. An unknown preset returns NOT_FOUND, a height outside the travel UNREACHABLE, and a body with no lift UNSUPPORTED.

## Time limits

| From | To | Limit | Enforced by |
|---|---|---|---|
| Unexpected contact | Silent and still | 0.3 s | Contact monitor, supervisor |
| Open hand | Base at rest | 0.5 s | Teleop mapper, arbiter (checked in CI) |
| Glove radio silent | Read as an open hand | 0.1 s | Glove receiver |
| Hold pulses stop | Everything still, or a watchdog stop | 1 s | Safety controller |
| Stop word | Motion halted | 0.5 s | Voice pipeline, supervisor |
| Motion enable silent | Read as false | 0.2 s | Every consumer (arbiter checked in CI) |
| Setpoints stop arriving | Hold position or zero speed | 100 to 200 ms | Controllers |
| Heartbeat lost | Watchdog stop | 500 ms | Safety controller |
| Skill paused | Returns SAFETY_STOP | 30 s | Skill servers |

## Base command chain rules

- The arbiter (`bb_skills/motion_arbiter`) gives priority to teleop, then skill, then Nav2. A source counts for 0.1, 0.25 and 0.5 s after its last command. It sends zero at 50 Hz whenever motion enable is false or silent for 0.2 s. It replaces `twist_mux`, whose lock fails closed on silence but then publishes nothing instead of zero, and whose lock is true for stop.
- The teleop mapper publishes only while a person drives, then 0.3 s of zeros, then nothing, so that in autonomous mode skill and Nav2 commands get through.
- The collision monitor slows the base so that the footprint, grown by 6 cm, never meets an obstacle within 1.2 s. Driving away is never slowed. Its sources are `/scan` and `/perceive/range_memory`, and a source silent for 0.5 s stops the base.
- Nav2's controller server is the only publisher of `/act/cmd_vel/nav`. Nav2 runs without its behaviour server, velocity smoother or collision monitor, so no other Nav2 node commands the base.
- The arm controllers are never switched. A skill that loses motion enable cancels its `FollowJointTrajectory` goal, and the controller holds.

## Replacing a stub

1. Write the real server in its package, on the name in the table above.
2. Add that name to `REAL_SERVERS` in `bb_bringup/launch/mock_robot.launch.py` and launch the real node there.
3. Add a contract test in the package that sends goals and checks every result code the server claims, including the failures.
4. Update the "Stub answers" column here.
