# bb_safety

Safety bridge, contact monitor, supervisor and session recorder.

The supervisor is written. The safety bridge, contact monitor and recorder are not yet: `bb_testing/mock_safety_bridge` stands in for the bridge on the mock robot.

| Component | In | Out |
|---|---|---|
| Safety bridge | `/safety/heartbeat`, freeze and pause requests | `/safety/state`, range sensors as `/sense/rangers/r<row>c<col>`, `/imu` |
| Supervisor | `/safety/state`, `/hmi/teleop`, `SetControlMode` | `/plan/mode`, `/safety/motion_enable` at 20 Hz, `/safety/heartbeat` |
| Contact monitor | joint efforts, `/sense/tray`, `/imu`, `DeclareContact` | freeze request |
| Session recorder | session open and close | MCAP bags |

## Supervisor

Four jobs, with the decisions in `supervisor_logic.py` so they test without ROS:

- **Stop state.** Anything but RUN from the safety bridge, or 0.25 s of silence from it, disables motion.
- **Control mode.** Manual or auto, set through `/plan/set_control_mode` and published latched on `/plan/mode` with an activity: stopped, idle, paused or running. A mode change drops any held pinch.
- **Motion enable.** True at 20 Hz only when the state is RUN and either the mode is auto, or the mode is manual and a TeleopIntent with the pinch held arrived in the last 0.1 s.
- **Heartbeat.** Sent on each tick that runs no later than 1.5 periods after the last, so a stalled loop starves the safety controller's watchdog.

If the supervisor dies, motion enable goes silent, and every consumer reads silence for 0.2 s as false.

It never switches arm controllers. They stay active, and a skill that loses motion enable cancels its trajectory goal, which makes the controller hold (agreed with the arm thread).

Not yet: `/perceive/people` (no detector exists yet, so it would hold the robot still in auto forever), the stop word, and freeze and pause requests to the bridge.
