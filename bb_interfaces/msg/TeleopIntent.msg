# What the person's hand asks for, published on /hmi/teleop at 50 Hz by a hand input adapter.
# Silence for 0.1 s must be read as hold false.

std_msgs/Header header

uint8 GESTURE_NONE=0
uint8 GESTURE_DRIVE=1     # axes: forward, unused, turn
uint8 GESTURE_REACH_XY=2  # axes: x, y, unused, in the base frame
uint8 GESTURE_REACH_Z=3   # axes: unused, unused, z
uint8 GESTURE_MENU=4
uint8 gesture

float32[3] axes  # Each in -1..1.
bool hold        # True while the pinch is held. Motion is allowed only while true.

uint8 EVENT_NONE=0
uint8 EVENT_TAP_WAKE=1
uint8 EVENT_TAP_MENU=2
uint8 EVENT_SELECT=3
uint8 EVENT_NEXT=4
uint8 event
