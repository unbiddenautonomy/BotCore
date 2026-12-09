"""
Check objects and fixtures in the bedroom suite.

They sit where they should, and the planner picks, opens or refuses each one as
bedroom_suite_items.yaml expects.

The plans use the real arm model from bb_description (as test_reach.py does), so these
tests take a minute or two. Door plans are not run here while the doors are on hold:
`python3 -m bb_sim.manipulation --doors` still plans them.
"""
import math

from bb_sim import manipulation
from bb_sim.home import footprint, polygon_gap
import numpy as np
import pytest

SCENE = manipulation.Scene.load()
OBJECTS = {obj['name']: obj for obj in SCENE.objects}


@pytest.fixture(scope='module')
def arm():
    return manipulation.Arm()


@pytest.fixture(scope='module')
def picks(arm):
    return {name: manipulation.plan_pick(SCENE, arm, obj) for name, obj in OBJECTS.items()}


def _inside(point, centre, size, yaw):
    dx, dy = point[0] - centre[0], point[1] - centre[1]
    u = math.cos(yaw) * dx + math.sin(yaw) * dy
    v = -math.sin(yaw) * dx + math.cos(yaw) * dy
    return abs(u) <= size[0] / 2 + 1e-9 and abs(v) <= size[1] / 2 + 1e-9


def test_every_object_rests_inside_what_it_stands_on():
    for obj in SCENE.objects:
        surface = obj['surface']
        if surface == 'floor':
            continue
        if surface in SCENE.boxes:
            box = SCENE.boxes[surface]
            centre, size, yaw, top = box['centre'], box['size'], box.get('yaw', 0.0), box['z'][1]
        else:
            below = SCENE.by_name[surface]
            centre, yaw = below['at'], below['yaw']
            size = below['size'][:2] if below['shape'] == 'box' else [below['size'][0]] * 2
            top = below['z'] + manipulation.grasp_rule.height(below)
            # Resting on another object, the centre must be over it; edges may hang over.
            assert _inside(obj['at'], centre, size, yaw), f'{obj["name"]} falls off {surface}'
            assert obj['z'] == pytest.approx(top)
            continue
        for corner in SCENE.outline(obj):
            assert _inside(corner, centre, size, yaw), f'{obj["name"]} hangs off {surface}'
        assert obj['z'] == pytest.approx(top)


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
            if a['surface'] == b['surface']:   # side by side on the same surface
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
    if expect in ('pick', 'blocked'):
        assert plan['status'] == expect, f'{name}: {plan["status"]}, {plan["reason"]}'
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


def test_the_open_gripper_boxes_sit_either_side_of_the_grasp():
    grasp = {'position': (1.0, 2.0, 0.5), 'axis': (0.0, 0.0, -1.0), 'jaw_yaw': 0.0,
             'width': 0.05}
    left, right, palm = manipulation.gripper_boxes(grasp)
    for (outline, (bottom, top)), sign in ((left, -1), (right, 1)):
        x = np.mean([p[0] for p in outline])
        assert x == pytest.approx(1.0 + sign * (0.025 + manipulation.FINGER_THICK / 2))
        assert bottom == pytest.approx(0.5)
    assert palm[1][0] == pytest.approx(0.5 + manipulation.FINGER_LENGTH)
    # Backed off along the axis (here, up), the boxes rise with it.
    raised = manipulation.gripper_boxes(grasp, offset=0.08)
    assert raised[0][1][0] == pytest.approx(0.58)


def test_a_neighbour_where_a_finger_goes_blocks_the_grasp_until_it_is_gone(arm):
    paste, holder = OBJECTS['toothpaste'], OBJECTS['toothbrush_holder']
    blocked = manipulation.plan_pick(SCENE, arm, paste)
    assert blocked['status'] == 'blocked' and 'toothbrush_holder' in blocked['blockers']
    alone = set(SCENE.by_name) - {holder['name']}
    assert manipulation.plan_pick(SCENE, arm, paste, present=alone)['status'] == 'pick'


def test_floor_clutter_where_the_base_parks_blocks_the_table_behind_it(arm):
    charger = OBJECTS['phone_charger']
    plan = manipulation.plan_pick(SCENE, arm, charger)
    assert plan['status'] == 'blocked' and plan['blockers'] == ['sock']
    present = set(SCENE.by_name) - {'sock'}
    assert manipulation.plan_pick(SCENE, arm, charger, present=present)['status'] == 'pick'


def test_something_resting_on_an_object_blocks_it():
    plan = manipulation.plan_pick(SCENE, None, OBJECTS['set_top_box'])
    assert plan['status'] == 'blocked' and plan['blockers'] == ['tv_remote']


@pytest.fixture(scope='module')
def cleared(arm):
    return {name: manipulation.clear_cluster(SCENE, arm, names)
            for name, names in manipulation.clusters(SCENE).items()}


def test_clearing_a_cluster_picks_what_can_be_picked_and_frees_what_was_blocked(cleared):
    for cluster, (rounds, left) in cleared.items():
        first = {name for name, _ in rounds[0]} if rounds else set()
        later = {name for r in rounds[1:] for name, _ in r}
        for name in manipulation.clusters(SCENE)[cluster]:
            expect = OBJECTS[name]['expect']
            if expect == 'pick':
                assert name in first, f'{cluster}: {name} not picked in the first round'
            elif expect == 'blocked' and name not in later:
                # Still blocked only under or behind something that can't be picked.
                plan = left[name]
                assert plan['status'] in ('blocked', 'no grasp', 'too heavy'), name
                for blocker in plan.get('blockers', []):
                    assert blocker in left, f'{name} waits on {blocker}, which was picked'
        for name, plan in left.items():
            assert plan['status'] != 'pick', f'{cluster}: {name} left though pickable'


def test_clearing_frees_the_blocked_examples(cleared):
    picked_later = {name for rounds, _ in cleared.values() for r in rounds[1:] for name, _ in r}
    assert {'toothpaste', 'phone_charger', 'spectacles_case'} <= picked_later


def test_floor_picks_reach_ahead_of_the_deck_edge(picks):
    # docs/arm_reach.md: the hand reaches the floor ahead of the base, never beside it.
    for name, obj in OBJECTS.items():
        plan = picks[name]
        if obj['surface'] == 'floor' and 'grasp' in plan:
            point = manipulation.to_base(plan['base'], plan['grasp']['position'])
            assert point[0] > SCENE.length / 2, name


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
