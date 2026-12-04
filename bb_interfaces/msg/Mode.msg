# Control mode, owned by the supervisor and published on /plan/mode.
# Numbered so that a zeroed message reads as manual and stopped.

uint8 CONTROL_MANUAL=0  # A person decides, through the glove or the phone page.
uint8 CONTROL_AUTO=1    # Voice, language to goal and the task executive decide.
uint8 control

uint8 ACTIVITY_STOPPED=0
uint8 ACTIVITY_IDLE=1
uint8 ACTIVITY_PAUSED=2
uint8 ACTIVITY_RUNNING=3
uint8 activity
