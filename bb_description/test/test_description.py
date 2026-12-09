"""The description must build for every body, and carry the five capability flags."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml

PKG = Path(__file__).resolve().parents[1]
XACRO = PKG / 'urdf' / 'bhidu.urdf.xacro'
ROBOT_YAML = PKG / 'config' / 'robot.yaml'
FLAGS = {'effort', 'has_lift', 'has_head_depth', 'has_wrist_depth', 'has_upper_rangers'}
FRAMES = {'base_link', 'lidar_link', 'head_camera_link', 'tray_link'}


def build(arm, lift, mock='true', **parts):
    doc = xacro.process_file(
        str(XACRO),
        mappings={'robot_yaml': str(ROBOT_YAML), 'arm': arm, 'lift': lift, 'mock': mock,
                  **parts})
    return ET.fromstring(doc.toxml())


@pytest.mark.parametrize('arm', ['so101', 'none'])
@pytest.mark.parametrize('lift', ['carriage', 'none'])
def test_builds_as_one_tree(arm, lift):
    robot = build(arm, lift)
    links = {link.get('name') for link in robot.findall('link')}
    children = [joint.find('child').get('link') for joint in robot.findall('joint')]
    assert len(children) == len(set(children)), 'a link has two parents'
    assert links - set(children) == {'base_link'}
    assert FRAMES <= links
    assert ('tcp' in links) == (arm == 'so101')
    assert ('wrist_camera_link' in links) == (arm == 'so101')


@pytest.mark.parametrize('lift,kind', [('carriage', 'prismatic'), ('none', 'fixed')])
def test_lift_joint_keeps_its_name(lift, kind):
    robot = build('so101', lift)
    assert robot.find("joint[@name='lift_joint']").get('type') == kind


def test_capability_flags_match_robot_yaml():
    caps = yaml.safe_load(ROBOT_YAML.read_text())['capabilities']
    assert set(caps) == FLAGS
    assert caps['effort'] in ('NONE', 'COARSE', 'TORQUE')
    element = build('so101', 'carriage').find('bb_capabilities')
    assert set(element.attrib) == FLAGS
    for flag in FLAGS - {'effort'}:
        assert element.get(flag) == str(caps[flag]).lower()


def test_ranger_grid_has_no_gap():
    cfg = yaml.safe_load(ROBOT_YAML.read_text())
    rng, geo = cfg['rangers'], cfg['geometry']
    assert rng['spacing'] <= 0.18
    top = rng['first_row_height'] + (rng['rows'] - 1) * rng['spacing']
    assert rng['first_row_height'] - geo['lidar_height'] <= rng['spacing']
    assert geo['mast_height'] - top <= rng['spacing']
    links = {link.get('name') for link in build('so101', 'carriage').findall('link')}
    assert sum('ranger_' in name for name in links) == rng['rows'] * rng['columns']


def test_mock_switches_every_plugin():
    for mock, expect in (('true', True), ('false', False)):
        robot = build('so101', 'carriage', mock)
        plugins = [p.text for p in robot.findall('ros2_control/hardware/plugin')]
        assert len(plugins) == 3
        assert all((p == 'mock_components/GenericSystem') == expect for p in plugins)


def test_one_real_part_among_mock_ones():
    """A part that has arrived runs its real plugin while the others stay mock."""
    hardware = yaml.safe_load(ROBOT_YAML.read_text())['hardware']
    for part in ('base', 'arm', 'lift'):
        robot = build('so101', 'carriage', 'true', **{f'mock_{part}': 'false'})
        for name in ('base', 'arm', 'lift'):
            plugin = robot.find(f"ros2_control[@name='bb_{name}']/hardware/plugin").text
            assert plugin == (hardware[name] if name == part else 'mock_components/GenericSystem')


def test_real_base_gets_its_drive_settings():
    """With mock:=false the base plugin gets every base_drive entry of robot.yaml."""
    cfg = yaml.safe_load(ROBOT_YAML.read_text())['base_drive']
    robot = build('so101', 'carriage', 'false')
    base = robot.find("ros2_control[@name='bb_base']/hardware")
    params = {p.get('name'): p.text for p in base.findall('param')}
    expected = {k: str(v).lower() if isinstance(v, bool) else str(v) for k, v in cfg.items()}
    assert params == expected
    mock = build('so101', 'carriage', 'true').find("ros2_control[@name='bb_base']/hardware")
    assert [p.get('name') for p in mock.findall('param')] == ['calculate_dynamics']
