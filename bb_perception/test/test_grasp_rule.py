"""The narrowest-side grasp rule, with no camera and no ROS."""
import math

from bb_perception import grasp_rule
import pytest


def thing(**kwargs):
    obj = {'shape': 'box', 'size': [0.18, 0.045, 0.022], 'yaw': 0.0, 'at': [1.0, 2.0],
           'z': 0.85}
    obj.update(kwargs)
    return obj


def test_a_box_is_gripped_across_its_narrowest_side_from_above():
    grasps, reason = grasp_rule.grasps(thing(), bearing=0.0)
    assert reason == ''
    top = grasps[0]
    assert top['kind'] == 'top' and top['axis'] == (0.0, 0.0, -1.0)
    # The jaws close across the 4.5 cm side, which runs along y: jaw yaw 90 degrees.
    assert math.isclose(abs(math.sin(top['jaw_yaw'])), 1.0, abs_tol=1e-9)
    assert top['width'] == pytest.approx(0.045 + grasp_rule.JAW_MARGIN)
    assert 0.85 < top['position'][2] < 0.85 + 0.022


def test_the_narrow_side_follows_the_object_yaw():
    grasps, _ = grasp_rule.grasps(thing(yaw=math.pi / 2), bearing=0.0)
    assert math.isclose(abs(math.cos(grasps[0]['jaw_yaw'])), 1.0, abs_tol=1e-9)


def test_a_tall_bottle_prefers_a_level_grasp_from_the_arm():
    bottle = thing(shape='cylinder', size=[0.07, 0.25], z=0.45)
    grasps, _ = grasp_rule.grasps(bottle, bearing=math.pi)
    assert grasps[0]['kind'] == 'side'
    assert grasps[0]['axis'] == pytest.approx((-1.0, 0.0, 0.0), abs=1e-9)
    assert grasps[0]['position'][2] == pytest.approx(0.45 + 0.1)


def test_flat_and_wide_things_get_a_reason_not_a_grasp():
    phone = thing(size=[0.16, 0.075, 0.009])
    grasps, reason = grasp_rule.grasps(phone, bearing=0.0)
    assert grasps == [] and 'too flat' in reason
    dabba = thing(shape='cylinder', size=[0.12, 0.09])
    grasps, reason = grasp_rule.grasps(dabba, bearing=0.0)
    assert grasps == [] and 'narrowest side 12 cm' in reason


def test_hints_grip_a_rim_a_fold_or_a_handle_on_the_near_side():
    thali = thing(shape='cylinder', size=[0.28, 0.025], hint='rim')
    rim = grasp_rule.grasps(thali, bearing=0.0)[0][0]
    # The arm looks along +x, so the near rim is on the -x side, 1 cm inside the edge.
    assert rim['position'][0] == pytest.approx(1.0 - 0.13)
    cloth = grasp_rule.grasps(thing(size=[0.3, 0.2, 0.04], hint='edge'), bearing=0.0)[0][0]
    assert cloth['position'][0] == pytest.approx(1.0 - 0.12)
    bucket = thing(shape='cylinder', size=[0.3, 0.3], z=0.0, hint='handle',
                   handle_height=0.08)
    handle = grasp_rule.grasps(bucket, bearing=0.0)[0][0]
    assert handle['position'] == pytest.approx((1.0, 2.0, 0.38))


def test_width_seen_from_the_side_of_a_turned_box():
    box = thing(size=[0.2, 0.04, 0.1], yaw=0.0)
    assert grasp_rule.width_seen(box, 0.0) == pytest.approx(0.04)
    assert grasp_rule.width_seen(box, math.pi / 2) == pytest.approx(0.2)
