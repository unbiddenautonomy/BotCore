"""The teleop mapper and game-controller adapter, without ROS."""
from bb_teleop.mapping import (
    GESTURE_DRIVE, GESTURE_NONE, joy_to_intent, JoyConfig, MapperConfig, STATE_RUN,
    TeleopMapper)
import pytest

CONTROL_AUTO = 1


def mapper():
    m = TeleopMapper(MapperConfig(max_speed=0.15, max_turn=0.6))
    m.on_safety_state(STATE_RUN)
    return m


def test_full_stick_is_full_speed():
    m = mapper()
    m.on_intent(GESTURE_DRIVE, (1.0, 0.0, -0.5), True, 0.0)
    assert m.command(0.0) == pytest.approx((0.15, -0.3))
    m.on_intent(GESTURE_DRIVE, (3.0, 0.0, 0.0), True, 0.0)
    assert m.command(0.0) == pytest.approx((0.15, 0.0))


def test_reversing_is_slow():
    m = mapper()
    m.on_intent(GESTURE_DRIVE, (-1.0, 0.0, 0.0), True, 0.0)
    assert m.command(0.0) == pytest.approx((-0.05, 0.0))


def test_open_hand_sends_a_zero_tail_then_goes_quiet():
    m = mapper()
    m.on_intent(GESTURE_DRIVE, (1.0, 0.0, 0.0), True, 0.0)
    m.command(0.0)
    m.on_intent(GESTURE_DRIVE, (1.0, 0.0, 0.0), False, 0.02)
    assert m.command(0.02) == (0.0, 0.0)
    assert m.command(0.3) == (0.0, 0.0)
    assert m.command(0.31) is None


def test_silence_reads_as_an_open_hand():
    m = mapper()
    m.on_intent(GESTURE_DRIVE, (1.0, 0.0, 0.0), True, 0.0)
    assert m.command(0.1)[0] > 0.0
    assert m.command(0.11) == (0.0, 0.0)


def test_drives_only_in_manual_mode_with_run_and_the_drive_gesture():
    m = mapper()
    m.on_intent(GESTURE_NONE, (1.0, 0.0, 0.0), True, 0.0)
    assert m.command(0.0) is None
    m.on_intent(GESTURE_DRIVE, (1.0, 0.0, 0.0), True, 0.0)
    m.on_mode(CONTROL_AUTO)
    assert m.command(0.0) is None
    m.on_mode(0)
    m.on_safety_state(2)
    assert m.command(0.0) is None


def test_small_stick_noise_is_ignored():
    m = mapper()
    m.on_intent(GESTURE_DRIVE, (0.03, 0.0, -0.04), True, 0.0)
    assert m.command(0.0) == (0.0, 0.0)


def test_game_controller_needs_the_deadman_button():
    config = JoyConfig()
    buttons = [0] * 8
    axes = [0.0, 0.8, 0.0, -0.2]
    assert joy_to_intent(buttons, axes, 0.0, config) == (GESTURE_NONE, (0.0, 0.0, 0.0), False)
    buttons[config.deadman_button] = 1
    assert joy_to_intent(buttons, axes, 0.0, config) == (
        GESTURE_DRIVE, (0.8, 0.0, -0.2), True)
    assert not joy_to_intent(buttons, axes, 0.2, config)[2]
    assert not joy_to_intent(buttons, axes, None, config)[2]
    assert not joy_to_intent([], [], 0.0, config)[2]
