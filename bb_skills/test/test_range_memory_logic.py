"""The range memory keeps near obstacles that fall between sensor rows."""
import math

from bb_skills.range_memory_logic import blind_range, RangeMemory
import numpy as np

FOV = math.radians(25.0)


def memory():
    return RangeMemory(FOV, max_range=1.2, blind_range=blind_range(0.18, FOV), max_age=60.0)


def test_blind_range_matches_the_grid():
    assert math.isclose(blind_range(0.18, FOV), 0.09 / math.tan(FOV / 2.0))
    assert 0.40 < blind_range(0.18, FOV) < 0.41


def test_a_sighting_is_kept_when_it_drops_out_of_view_up_close():
    m = memory()
    m.update([(0.0, 0.0, 0.0, 0.36, 0, 0.5)], (0.0, 0.0), 0.0)
    assert len(m.obstacles())
    # Nearer now, the seat is between the rows and the sensor sees nothing.
    m.update([(0.3, 0.0, 0.0, 0.36, 0, math.inf)], (0.3, 0.0), 1.0)
    assert np.all(np.isclose(m.obstacles()[:, 0], 0.5, atol=0.02))


def test_a_far_look_through_clears_it():
    m = memory()
    m.update([(0.0, 0.0, 0.0, 0.36, 0, 0.5)], (0.0, 0.0), 0.0)
    m.update([(-0.3, 0.0, 0.0, 0.36, 0, math.inf)], (-0.3, 0.0), 1.0)
    assert not len(m.obstacles())


def test_another_row_does_not_clear_it():
    m = memory()
    m.update([(0.0, 0.0, 0.0, 0.72, 2, 0.5)], (0.0, 0.0), 0.0)
    m.update([(-0.3, 0.0, 0.0, 0.36, 0, math.inf)], (-0.3, 0.0), 1.0)
    assert len(m.obstacles())


def test_old_or_distant_points_are_forgotten_and_repeats_merge():
    m = memory()
    for step in range(20):
        m.update([(0.0, 0.0, 0.0, 0.36, 0, 0.5)], (0.0, 0.0), step * 0.1)
    assert len(m.obstacles()) <= 15
    m.update([], (0.0, 0.0), 62.0)
    assert not len(m.obstacles())
    m.update([(0.0, 0.0, 0.0, 0.36, 0, 0.5)], (0.0, 0.0), 63.0)
    m.update([], (4.0, 0.0), 63.1)
    assert not len(m.obstacles())
