# State of the safety controller, published by the safety bridge on /safety/state.
# Numbered so that a zeroed message reads as a stop, never as RUN.

std_msgs/Header header

uint8 STATE_ESTOP=0     # Red button. Cleared by a reset at the robot.
uint8 STATE_WATCHDOG=1  # Lost heartbeat or failed hold check. Cleared by a reset at the robot.
uint8 STATE_FREEZE=2    # Unexpected contact, tug, push or tilt. Cleared by the release button only.
uint8 STATE_PAUSE=3     # A person close by, released pinch, or the stop word.
uint8 STATE_RUN=4       # Motion may be enabled.
uint8 state

# Why the state is not RUN. A new cause is a new bit.
uint32 CAUSE_ESTOP=1
uint32 CAUSE_HEARTBEAT=2
uint32 CAUSE_HOLD_RELEASED=4
uint32 CAUSE_CONTACT=8
uint32 CAUSE_BUMPER=16
uint32 CAUSE_FLOOR_DROP=32
uint32 CAUSE_EDGE=64            # Table-edge range sensor on the tray rim.
uint32 CAUSE_TILT=128
uint32 CAUSE_STOP_WORD=256
uint32 CAUSE_UPPER_OBSTACLE=512 # Forward range sensor above the lidar slice.
uint32 causes

bool relays_closed  # True when the motor power relays are closed.
bool hold_line      # True while hold pulses arrive on the hold wire.
