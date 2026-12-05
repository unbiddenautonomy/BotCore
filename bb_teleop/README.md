# bb_teleop

Hand input adapters and the teleop mapper, for manual mode.

| Component | In | Out |
|---|---|---|
| Game-controller adapter (`joy_adapter`) | `/joy` | `/hmi/teleop` at 50 Hz |
| Teleop mapper (`teleop_mapper`) | `/hmi/teleop`, `/safety/state`, `/plan/mode` | `/act/cmd_vel/teleop` |

Silence on `/hmi/teleop` for 0.1 s reads as an open hand. An open hand must bring the base to rest within 0.5 s, and `bb_bringup/test/test_base_driving.py` checks that.

The mapper drives only in manual mode, with the safety state RUN, the drive gesture and the pinch held. Full stick is the speed cap from `robot.yaml`. When the hand opens it sends 0.3 s of zeros and then nothing, so the arbiter can fall through to skill and Nav2 commands in autonomous mode.

## Game controller

    ros2 launch bb_teleop game_controller.launch.py

Hold the left shoulder button to drive: left stick forward and back, right stick to turn. Let go to stop. The button and axis numbers are in `config/game_controller.yaml`.

Arm jogging, skill goals and mode requests from the hand come later, with the arm skills and the HMI. The glove and phone adapters come with their hardware.
