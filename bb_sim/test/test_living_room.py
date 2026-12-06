"""
Check the demo living room's chores: picks, switch presses, wipes and letting go.

Every object, switch, spill and container must come out as living_room_items.yaml
expects, with the real arm model (as test_bedroom_items.py does). The plans take about a
minute.
"""
import math

from bb_sim import chores, manipulation
from bb_sim.home import polygon_gap
import numpy as np
import pytest

CHORES = chores.Chores.load()
SCENE = CHORES.scene


@pytest.fixture(scope='module')
def arm():
    return manipulation.Arm()


@pytest.fixture(scope='module')
def presses(arm):
    return {switch['name']: chores.plan_press(CHORES, arm, board, switch)
            for board, switch in CHORES.switches}


@pytest.fixture(scope='module')
def wipes(arm):
    return {spill['name']: (chores.plan_floor_wipe(CHORES, arm, spill)
                            if spill['surface'] == 'floor'
                            else chores.plan_wipe(CHORES, arm, spill))
            for spill in CHORES.spills}


def _inside_box(point, box, margin=0.0):
    dx, dy = point[0] - box['centre'][0], point[1] - box['centre'][1]
    yaw = float(box.get('yaw', 0.0))
    u = math.cos(yaw) * dx + math.sin(yaw) * dy
    v = -math.sin(yaw) * dx + math.cos(yaw) * dy
    return abs(u) <= box['size'][0] / 2 - margin and abs(v) <= box['size'][1] / 2 - margin


def test_objects_rest_on_their_surfaces_without_overlapping():
    for obj in SCENE.objects:
        if obj['surface'] in SCENE.boxes:
            for corner in SCENE.outline(obj):
                assert _inside_box(corner, SCENE.boxes[obj['surface']]), obj['name']
        elif obj['surface'] == 'floor':
            assert SCENE.indoor(obj['at']), obj['name']
            assert SCENE.home.clearance(SCENE.outline(obj))[0] > 0.02, obj['name']
    for i, a in enumerate(SCENE.objects):
        for b in SCENE.objects[i + 1:]:
            if a['surface'] == b['surface']:
                assert polygon_gap(SCENE.outline(a), SCENE.outline(b)) > 0.005, \
                    f'{a["name"]} and {b["name"]} overlap'


def test_every_pick_comes_out_as_expected(arm):
    for obj in SCENE.objects:
        plan = manipulation.plan_pick(SCENE, arm, obj)
        outcome = plan['status'] + ': ' + plan.get('reason', '')
        assert obj['expect'] in outcome, f'{obj["name"]}: {outcome}'


def test_switches_sit_on_a_wall_and_name_what_they_run():
    names = [switch['name'] for _, switch in CHORES.switches]
    assert len(names) == len(set(names))
    half = SCENE.home.wall_thickness / 2
    walls = np.array(SCENE.home.walls)
    for _, switch in CHORES.switches:
        assert switch['controls']
        face = np.array(switch['at'][:2])
        gap = manipulation._point_segments(face[None], walls[:, :2], walls[:, 2:]).min()
        assert half < gap < half + 0.05, f'{switch["name"]} is {gap - half:.3f} m off a wall'


def test_every_switch_press_comes_out_as_expected(presses):
    for _, switch in CHORES.switches:
        plan = presses[switch['name']]
        outcome = plan['status'] + ': ' + plan.get('reason', '')
        assert switch['expect'] in outcome, f'{switch["name"]}: {outcome}'


def test_a_press_puts_the_tip_on_the_switch_pointing_into_the_wall(arm, presses):
    for board, switch in CHORES.switches:
        plan = presses[switch['name']]
        if plan['status'] != 'press':
            continue
        tool = arm.tcp(plan['q'], plan['lift'])
        tip = manipulation.to_map(plan['base'], tool[:3, 3][None])[0]
        assert np.linalg.norm(tip - np.array(switch['at'])) < 0.01, switch['name']
        yaw = plan['base'][2]
        axis = np.array([math.cos(yaw) * tool[0, 2] - math.sin(yaw) * tool[1, 2],
                         math.sin(yaw) * tool[0, 2] + math.cos(yaw) * tool[1, 2], tool[2, 2]])
        into = -np.array([*board['normal'], 0.0])
        assert axis @ into > math.cos(chores.PRESS_TILT + 0.01), switch['name']


def test_a_switch_too_high_says_how_high_the_hand_reaches(presses):
    plan = presses['entrance_light']
    assert plan['status'] == 'out of reach'
    assert 'the hand presses up to' in plan['reason']


def test_every_spill_is_wiped_as_expected(wipes):
    for spill in CHORES.spills:
        plan = wipes[spill['name']]
        assert plan['status'] == spill['expect'], f'{spill["name"]}: {plan}'
        if plan['status'] == 'wipe':
            assert plan['covered'] == 1.0


def test_a_floor_wipe_drives_forward_with_the_wheels_off_the_patch(wipes):
    spill = next(s for s in CHORES.spills if s['surface'] == 'floor')
    plan = wipes[spill['name']]
    assert plan['mode'] == 'drive' and plan['lines']
    patch = manipulation.footprint((*spill['at'], spill.get('yaw', 0.0)), *spill['size'])
    for line in plan['lines']:
        heading = line['start'][2]
        for t in np.linspace(0.0, 1.0, 9):
            pose = (*(a + t * (b - a) for a, b in zip(line['start'][:2], line['end'][:2])),
                    heading)
            assert SCENE.base_clear(pose)[0], pose
            for wheel in chores.wheels(pose):
                assert polygon_gap(wheel, patch) > 0.0, 'a wheel runs through the spill'
        ahead = np.array([math.cos(heading), math.sin(heading)])
        assert np.dot(np.subtract(line['end'][:2], line['start'][:2]), ahead) > 0.0


def test_things_can_be_let_go_over_every_container(arm):
    for container in CHORES.containers:
        plan = chores.plan_release(CHORES, arm, container)
        assert plan['status'] == container['expect'], f'{container["name"]}: {plan}'
