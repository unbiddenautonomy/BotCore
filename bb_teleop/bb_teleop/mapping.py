"""
What the teleop mapper and the game-controller adapter decide, with no ROS.

Times are seconds on one monotonic clock.
"""
from dataclasses import dataclass

GESTURE_NONE, GESTURE_DRIVE = 0, 1
CONTROL_MANUAL = 0
STATE_RUN = 4


def clamp(value, limit=1.0):
    return max(-limit, min(limit, value))


def deadband(value, band):
    return 0.0 if abs(value) < band else value


@dataclass
class MapperConfig:
    max_speed: float = 0.15        # m/s at full stick.
    max_turn: float = 0.6          # rad/s at full stick.
    max_reverse: float = 0.05      # m/s at full stick back: nothing sees behind the base.
    teleop_timeout: float = 0.1    # Silence reads as an open hand.
    deadband: float = 0.05
    zero_tail: float = 0.3         # s of zero commands after the hand opens.


class TeleopMapper:
    """
    Turn the hand's intent into base velocity.

    Drives only in manual mode, with the safety state RUN, a fresh intent, a held
    pinch and the drive gesture. When any of those stops, it sends zero for a short
    tail and then goes quiet, so that in autonomous mode lower-priority commands
    reach the arbiter.
    """

    def __init__(self, config=None):
        self.config = config or MapperConfig()
        self._intent = None
        self._intent_time = None
        self._control = CONTROL_MANUAL
        self._safety_run = False
        self._active_until = None

    def on_intent(self, gesture, axes, hold, now):
        self._intent = (gesture, tuple(axes), hold)
        self._intent_time = now

    def on_mode(self, control):
        self._control = control

    def on_safety_state(self, state):
        self._safety_run = state == STATE_RUN

    def driving(self, now):
        if self._intent is None or now - self._intent_time > self.config.teleop_timeout:
            return False
        gesture, _axes, hold = self._intent
        return (hold and gesture == GESTURE_DRIVE and self._control == CONTROL_MANUAL
                and self._safety_run)

    def command(self, now):
        """Return (linear, angular) to publish now, or None to stay quiet."""
        if self.driving(now):
            self._active_until = now + self.config.zero_tail
            axes = self._intent[1]
            forward = clamp(deadband(axes[0], self.config.deadband))
            turn = clamp(deadband(axes[2], self.config.deadband))
            cap = self.config.max_speed if forward >= 0.0 else self.config.max_reverse
            speed = forward * cap
            return speed, turn * self.config.max_turn
        if self._active_until is not None and now <= self._active_until:
            return 0.0, 0.0
        self._active_until = None
        return None


@dataclass
class JoyConfig:
    deadman_button: int = 4        # Left shoulder button on most pads.
    forward_axis: int = 1          # Left stick, up is positive.
    turn_axis: int = 3             # Right stick, left is positive.
    joy_timeout: float = 0.1       # Silence from the pad reads as an open hand.


def joy_to_intent(buttons, axes, joy_age, config=None):
    """Return (gesture, axes[3], hold) for one game-controller reading of a given age."""
    config = config or JoyConfig()

    def axis(index):
        return clamp(axes[index]) if 0 <= index < len(axes) else 0.0

    fresh = joy_age is not None and joy_age <= config.joy_timeout
    held = (fresh and 0 <= config.deadman_button < len(buttons)
            and bool(buttons[config.deadman_button]))
    if not held:
        return GESTURE_NONE, (0.0, 0.0, 0.0), False
    return GESTURE_DRIVE, (axis(config.forward_axis), 0.0, axis(config.turn_axis)), True
