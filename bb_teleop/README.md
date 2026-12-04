# bb_teleop

Hand input adapters and the teleop mapper, for manual mode.

Empty for now.

| Component | In | Out |
|---|---|---|
| Hand input adapter | glove receiver, game controller or phone page | `/hmi/teleop` at 50 Hz |
| Teleop mapper | `/hmi/teleop`, `/safety/state`, `/plan/mode` | `/act/cmd_vel/teleop`, arm jog twists, skill goals and cancels, `SetControlMode` |

Silence on `/hmi/teleop` for 0.1 s reads as an open hand. An open hand must bring the base to rest within 0.5 s.
