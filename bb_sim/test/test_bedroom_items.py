"""
Check objects and fixtures in the bedroom suite.

They sit where they should, and the planner picks, opens or refuses each one as
bedroom_suite_items.yaml expects.

The plans use the real arm model from bb_description (as test_reach.py does), so these
tests take a minute or two.
"""
import math

from bb_sim import manipulation
from bb_sim.home import footprint, polygon_gap
import numpy as np
import pytest

SCENE = manipulation.Scene.load()
OBJECTS = {obj['name']: obj for obj in SCENE.objects}
FIXTURES = {fixture['name']: fixture for fixture in SCENE.fixtures}


@pytest.fixture(scope='module')
def arm():
    return manipulation.Arm()


@pytest.fixture(scope='module')
def picks(arm):
    return {name: manipulation.plan_pick(SCENE, arm, obj) for name, obj in OBJECTS.items()}


@pytest.fixture(scope='module')
def opens(arm):
    return {name: manipulation.plan_fixture(SCENE, arm, fixture)
            for name, fixture in FIXTURES.items()}


def test_every_surface_object_rests_inside_its_surface():
    for obj in SCENE.objects:
        if obj['surface'] == 'floor':
            continue
        box = SCENE.boxes[obj['surface']]
        yaw = box.get('yaw', 0.0)
        for x, y in SCENE.outline(obj):
            dx, dy = x - box['centre'][0], y - box['centre'][1]
            u = math.cos(yaw) * dx + math.sin(yaw) * dy
            v = -math.sin(yaw) * dx + math.cos(yaw) * dy
            assert abs(u) <= box['size'][0] / 2 and abs(v) <= box['size'][1] / 2, \
                f'{obj["name"]} hangs off {obj["surface"]}'
        assert obj['z'] == pytest.approx(box['z'][1])


def test_floor_objects_are_indoors_clear_of_furniture_and_the_shower():
    for obj in SCENE.objects:
        if obj['surface'] != 'floor':
            continue
        outline = SCENE.outline(obj)
        assert SCENE.indoor(obj['at']), obj['name']
        gap, nearest = SCENE.home.clearance(outline)
        assert gap > 0.02, f'{obj["name"]} touches {nearest}'
        assert not SCENE.in_keepout(outline), obj['name']


def test_objects_do_not_overlap():
    for i, a in enumerate(SCENE.objects):
        for b in SCENE.objects[i + 1:]:
            if a['surface'] == b['surface']:
                gap = polygon_gap(SCENE.outline(a), SCENE.outline(b))
                assert gap > 0.005, f'{a["name"]} and {b["name"]} overlap'


def test_the_indoor_mask_keeps_out_the_rooms_beyond_the_closed_doors():
    assert SCENE.indoor((3.0, 5.6))       # the start pose
    assert SCENE.indoor((2.0, 2.0))       # the bathroom, through its open doorway
    assert SCENE.indoor((5.8, 2.0))       # the dressing area, through the glass door
    assert not SCENE.indoor((6.0, 7.0))   # beyond the bedroom's east wall
    assert not SCENE.indoor((0.3, 8.0))   # beyond the west wall


@pytest.mark.parametrize('name', sorted(OBJECTS))
def test_pick_matches_what_the_items_file_expects(picks, name):
    plan, expect = picks[name], OBJECTS[name]['expect']
    if expect == 'pick':
        assert plan['status'] == 'pick', f'{name}: {plan["status"]}, {plan["reason"]}'
    else:
        assert plan['status'] != 'pick' and expect in plan['reason'], \
            f'{name}: expected "{expect}", got {plan["status"]}: {plan["reason"]}'


def test_each_pick_parks_clear_and_holds_the_grasp_still(arm, picks):
    for name, plan in picks.items():
        if 'base' not in plan:
            continue
        clear, why = SCENE.base_clear(plan['base'])
        assert clear, f'{name}: base {why}'
        assert 0.0 <= plan['lift'] <= arm.travel
        pose = arm.tcp(plan['q'], plan['lift'])
        grasp = plan['grasp']
        target = manipulation.to_base(plan['base'], grasp['position'])
        assert np.linalg.norm(pose[:3, 3] - target) < 0.01, name
        axis = manipulation.dir_to_base(plan['base'], grasp['axis'])
        assert pose[:3, 2] @ axis > math.cos(manipulation.GRASP_TILT + 0.05), name


def test_floor_picks_reach_ahead_of_the_deck_edge(picks):
    # docs/arm_reach.md: the hand reaches the floor ahead of the base, never beside it.
    for name, obj in OBJECTS.items():
        plan = picks[name]
        if obj['surface'] == 'floor' and 'grasp' in plan:
            point = manipulation.to_base(plan['base'], plan['grasp']['position'])
            assert point[0] > SCENE.length / 2, name


@pytest.mark.parametrize('name', sorted(FIXTURES))
def test_fixture_opens_as_far_as_the_items_file_expects(opens, name):
    plan, expect = opens[name], FIXTURES[name]['expect']
    if expect == 'open':
        assert plan['status'] == 'open', f'{name}: {plan["status"]} at {plan["reached"]}, ' \
            f'{plan["reason"]}'
    else:
        assert plan['status'] in ('open', 'partly open'), f'{name}: {plan["reason"]}'
        assert plan['reached'] >= float(expect) - 1e-9, name


def test_every_opening_stage_parks_clear_of_the_moving_part(opens):
    for name, plan in opens.items():
        motion = manipulation.MOTIONS[FIXTURES[name]['kind']](FIXTURES[name])
        previous = 0.0
        for stage in plan['stages']:
            assert stage['from'] == pytest.approx(previous), f'{name} skips a range'
            previous = stage['to']
            assert SCENE.base_clear(stage['base'])[0], f'{name}: stage base not clear'
            values = np.arange(stage['from'], stage['to'] + 1e-9, motion.step)
            clear = manipulation._parts_clear(SCENE, stage['base'], motion, list(values))
            assert clear.all(), f'{name}: the moving part meets the base'


def test_the_first_stage_of_every_fixture_takes_the_handle(opens):
    for name, plan in opens.items():
        if plan['stages']:
            assert plan['stages'][0]['mode'] == 'handle', name


def test_segment_rectangle_gap_matches_the_slow_polygon_gap():
    rng = np.random.default_rng(3)
    pose = (1.0, 2.0, 0.6)
    corners = footprint(pose, 0.56, 0.48)
    a = rng.uniform(0.0, 2.0, (300, 2)) + [0.0, 1.0]
    b = rng.uniform(0.0, 2.0, (300, 2)) + [0.0, 1.0]
    fast = manipulation._segment_rect_gaps(pose, 0.28, 0.24, a, b)
    slow = [polygon_gap(corners, [tuple(p), tuple(q)]) for p, q in zip(a, b)]
    assert np.allclose(fast, slow, atol=1e-9)


def test_fast_footprint_clearance_matches_home_clearance():
    rng = np.random.default_rng(1)
    for _ in range(200):
        pose = (rng.uniform(0.5, 7.4), rng.uniform(0.5, 11.2), rng.uniform(0, 2 * math.pi))
        corners = footprint(pose, SCENE.length, SCENE.width)
        assert SCENE.shapes.gap(corners)[0] == pytest.approx(
            SCENE.home.clearance(corners)[0], abs=1e-9)
