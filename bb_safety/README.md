# bb_safety

Safety bridge, contact monitor, supervisor and session recorder.

Empty for now. `bb_testing/mock_supervisor` stands in for the supervisor and the safety bridge.

| Component | In | Out |
|---|---|---|
| Safety bridge | `/safety/heartbeat`, freeze and pause requests | `/safety/state`, range sensors as `/sense/rangers/r<row>c<col>`, `/imu` |
| Supervisor | `/safety/state`, `/hmi/teleop`, `/perceive/people`, `SetControlMode` | `/plan/mode`, `/safety/motion_enable` at 20 Hz, `/safety/heartbeat` |
| Contact monitor | joint efforts, `/sense/tray`, `/imu`, `DeclareContact` | freeze request |
| Session recorder | session open and close | MCAP bags |

The supervisor has four jobs: the stop state, the control mode, motion enable and the heartbeat. It is the only node that switches arm controllers. If it dies, motion enable goes silent, and every consumer reads silence for 0.2 s as false.
