# Safety controller firmware

Empty for now. It arrives with stage 1 (bench).

One codebase that builds for a Raspberry Pi Pico 2 and a Teensy 4.1. It owns the motor power relays, the hardware watchdog, the heartbeat, the hold line, tilt, bumper, floor drop and the range sensors. The relays are open by default and every fault ends in a stop. It talks to `bb_safety`'s safety bridge over serial with COBS framing and a CRC.

This folder is not a ROS package and colcon ignores it.
