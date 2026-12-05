"""The arbiter's choice of command, without ROS."""
from bb_skills.arbiter_logic import Arbiter

SOURCES = [('teleop', 0.1), ('skill', 0.25), ('nav', 0.5)]


def enabled_arbiter():
    arbiter = Arbiter(SOURCES, enable_timeout=0.2)
    arbiter.on_enable(True, 0.0)
    return arbiter


def test_priority_is_teleop_then_skill_then_nav():
    arbiter = enabled_arbiter()
    arbiter.on_command('nav', 'n', 0.0)
    assert arbiter.choose(0.0) == ('nav', 'n')
    arbiter.on_command('skill', 's', 0.0)
    assert arbiter.choose(0.0) == ('skill', 's')
    arbiter.on_command('teleop', 't', 0.0)
    assert arbiter.choose(0.0) == ('teleop', 't')


def test_a_stale_source_gives_way():
    arbiter = enabled_arbiter()
    arbiter.on_command('teleop', 't', 0.0)
    arbiter.on_command('nav', 'n', 0.0)
    assert arbiter.choose(0.11) == ('nav', 'n')
    assert arbiter.choose(0.51) == (None, None)


def test_enable_false_or_silent_means_zero():
    arbiter = enabled_arbiter()
    arbiter.on_command('teleop', 't', 0.15)
    assert arbiter.choose(0.2) == ('teleop', 't')
    assert arbiter.choose(0.21) == (None, None)  # Enable silent for more than 0.2 s.
    arbiter.on_enable(False, 0.22)
    assert arbiter.choose(0.22) == (None, None)
    assert Arbiter(SOURCES).choose(0.0) == (None, None)  # Never heard enable at all.
