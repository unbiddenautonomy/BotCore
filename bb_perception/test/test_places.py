"""Places load from a home file or a places file."""
from pathlib import Path

from bb_perception.places import load_places, parse_places
import pytest


def test_short_and_long_forms():
    places = parse_places({'places': {
        'sofa_side': [2.0, 1.3, -1.5708],
        'dining_table': {'pose': [5.6, 1.6, 1.5708], 'height_preset': 'table'}}})
    assert places['sofa_side'][:3] == pytest.approx((2.0, 1.3, -1.5708))
    assert places['sofa_side'][3] == ''
    assert places['dining_table'][3] == 'table'


def test_empty_and_bad_files():
    assert parse_places({}) == {}
    assert parse_places(None) == {}
    assert load_places('') == {}
    with pytest.raises(ValueError):
        parse_places({'places': {'nowhere': [float('nan'), 0.0, 0.0]}})


def test_a_sim_home_works_as_a_places_file():
    home = Path(__file__).resolve().parents[2] / 'bb_sim' / 'homes' / 'sample_home.yaml'
    assert 'charge_spot' in load_places(str(home))
