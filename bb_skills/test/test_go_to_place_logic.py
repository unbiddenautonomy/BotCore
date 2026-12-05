"""GoToPlace pauses on motion enable and maps Nav2 failures to skill codes."""
from bb_skills.go_to_place_logic import (
    BLOCKED, code_for_nav_failure, FAULT, PauseClock, UNREACHABLE)


def test_nav_failures_map_to_codes():
    assert code_for_nav_failure(204)[0] == UNREACHABLE
    assert code_for_nav_failure(105)[0] == BLOCKED
    assert code_for_nav_failure(0)[0] == FAULT


def test_pause_then_resume_then_safety_stop():
    clock = PauseClock(enable_timeout=0.2, pause_limit=30.0)
    assert clock.step(0.0) == 'paused'  # Never heard motion enable.
    clock.on_enable(True, 1.0)
    assert clock.step(1.1) == 'run'
    assert clock.step(1.3) == 'paused'  # Silent for more than 0.2 s.
    clock.on_enable(True, 20.0)
    assert clock.step(20.0) == 'run'  # The pause clock restarts on resume.
    clock.on_enable(False, 21.0)
    assert clock.step(21.0) == 'paused'
    assert clock.step(50.9) == 'paused'
    assert clock.step(51.1) == 'safety_stop'
