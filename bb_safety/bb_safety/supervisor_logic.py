"""
The supervisor's decisions, as plain Python: no ROS, so they can be tested alone.

Four jobs: the stop state (read from the safety bridge), the control mode,
motion enable, and the heartbeat. Times are seconds on one monotonic clock.
"""
from dataclasses import dataclass

# Mirrors of the message constants, so this module needs no ROS.
STATE_ESTOP, STATE_WATCHDOG, STATE_FREEZE, STATE_PAUSE, STATE_RUN = range(5)
CONTROL_MANUAL, CONTROL_AUTO = 0, 1
ACTIVITY_STOPPED, ACTIVITY_IDLE, ACTIVITY_PAUSED, ACTIVITY_RUNNING = range(4)


@dataclass
class SupervisorConfig:
    rate_hz: float = 20.0
    teleop_timeout: float = 0.1       # Silence on /hmi/teleop reads as an open hand.
    safety_state_timeout: float = 0.25  # Silence from the safety bridge reads as a stop.
    late_factor: float = 1.5          # A tick this many periods late withholds the heartbeat.


class SupervisorLogic:

    def __init__(self, config=None, control=CONTROL_MANUAL):
        self.config = config or SupervisorConfig()
        self.control = control
        self._safety_state = None
        self._safety_time = None
        self._hold_time = None
        self._last_tick = None

    # Inputs

    def on_safety_state(self, state, now):
        self._safety_state = state
        self._safety_time = now

    def on_teleop(self, hold, now):
        self._hold_time = now if hold else None

    def set_control(self, control):
        """Change the control mode. Return (accepted, detail)."""
        if control not in (CONTROL_MANUAL, CONTROL_AUTO):
            return False, f'unknown control mode {control}'
        changed = control != self.control
        self.control = control
        # A hold from before the switch never carries over into the new mode.
        self._hold_time = None
        return True, 'changed' if changed else 'already in that mode'

    # Outputs

    def safety_state(self, now):
        """Return the bridge's state, or None when it is silent, which reads as a stop."""
        if self._safety_time is None or now - self._safety_time > self.config.safety_state_timeout:
            return None
        return self._safety_state

    def held(self, now):
        return self._hold_time is not None and now - self._hold_time <= self.config.teleop_timeout

    def motion_enable(self, now):
        if self.safety_state(now) != STATE_RUN:
            return False
        return self.control == CONTROL_AUTO or self.held(now)

    def activity(self, now):
        state = self.safety_state(now)
        if state == STATE_PAUSE:
            return ACTIVITY_PAUSED
        if state != STATE_RUN:
            return ACTIVITY_STOPPED
        return ACTIVITY_RUNNING if self.motion_enable(now) else ACTIVITY_IDLE

    def tick(self, now):
        """Call once per control period. Return True when the heartbeat may be sent."""
        period = 1.0 / self.config.rate_hz
        late = self.config.late_factor * period
        on_time = self._last_tick is None or now - self._last_tick <= late
        self._last_tick = now
        return on_time
