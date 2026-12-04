# Pinch glove firmware

Empty for now. It arrives with stage 1 (bench).

M5StickS3 hand unit and an ESP32-C3 receiver, linked by ESP-NOW. The firmware owns sleep and wake, the pad-resistance threshold, and release on a jolt or a tilt. All three end as hold false.

This folder is not a ROS package and colcon ignores it.
