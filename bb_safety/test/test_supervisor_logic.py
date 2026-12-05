"""The supervisor's decisions: when motion is enabled, the mode, and the heartbeat."""
from bb_safety.supervisor_logic import (
    ACTIVITY_IDLE, ACTIVITY_PAUSED, ACTIVITY_RUNNING, ACTIVITY_STOPPED, CONTROL_AUTO,
    CONTROL_MANUAL, STATE_ESTOP, STATE_FREEZE, STATE_PAUSE, STATE_RUN, SupervisorLogic)


def running(control=CONTROL_MANUAL):
    logic = SupervisorLogic(control=control)
    logic.on_safety_state(STATE_RUN, 0.0)
    return logic


def test_manual_mode_enables_only_while_the_pinch_is_held():
    logic = running()
    assert not logic.motion_enable(0.0)
    logic.on_teleop(True, 0.0)
    assert logic.motion_enable(0.05)
    assert logic.activity(0.05) == ACTIVITY_RUNNING
    logic.on_teleop(False, 0.06)
    assert not logic.motion_enable(0.07)
    assert logic.activity(0.07) == ACTIVITY_IDLE


def test_silence_on_teleop_reads_as_an_open_hand():
    logic = running()
    logic.on_safety_state(STATE_RUN, 0.1)
    logic.on_teleop(True, 0.0)
    assert logic.motion_enable(0.1)
    assert not logic.motion_enable(0.11)


def test_auto_mode_enables_without_a_hand():
    assert running(CONTROL_AUTO).motion_enable(0.1)


def test_any_state_but_run_disables():
    for state in (STATE_ESTOP, STATE_FREEZE, STATE_PAUSE):
        logic = running(CONTROL_AUTO)
        logic.on_safety_state(state, 0.0)
        assert not logic.motion_enable(0.0)
    logic.on_safety_state(STATE_PAUSE, 0.0)
    assert logic.activity(0.0) == ACTIVITY_PAUSED
    logic.on_safety_state(STATE_FREEZE, 0.0)
    assert logic.activity(0.0) == ACTIVITY_STOPPED


def test_silent_safety_bridge_reads_as_a_stop():
    logic = running(CONTROL_AUTO)
    assert logic.motion_enable(0.25)
    assert not logic.motion_enable(0.26)
    assert logic.activity(0.26) == ACTIVITY_STOPPED
    assert not SupervisorLogic(control=CONTROL_AUTO).motion_enable(0.0)


def test_mode_switch_drops_a_held_pinch_and_refuses_unknown_modes():
    logic = running()
    logic.on_teleop(True, 0.0)
    assert logic.set_control(CONTROL_AUTO)[0]
    assert logic.set_control(CONTROL_MANUAL)[0]
    assert not logic.motion_enable(0.01)
    accepted, detail = logic.set_control(99)
    assert not accepted and '99' in detail
    assert logic.control == CONTROL_MANUAL


def test_heartbeat_only_while_the_loop_runs_on_time():
    logic = running()
    assert logic.tick(0.0)
    assert logic.tick(0.05)
    assert logic.tick(0.12)       # 1.4 periods: still on time
    assert not logic.tick(0.30)   # 3.6 periods: late
    assert logic.tick(0.35)
