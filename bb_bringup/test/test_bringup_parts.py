"""bringup.launch.py finds the drivers that are built, and names the ones that are not."""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml

LAUNCH = os.path.join(get_package_share_directory('bb_bringup'), 'launch', 'bringup.launch.py')
ROBOT = os.path.join(get_package_share_directory('bb_description'), 'config', 'robot.yaml')
ALL_MOCK = {'base': 'mock', 'arm': 'mock', 'lift': 'mock', 'lidar': 'sim', 'safety': 'mock'}


def load():
    spec = importlib.util.spec_from_file_location('bringup_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_base_plugin_is_found_and_unwritten_plugins_are_not():
    bringup = load()
    assert bringup.plugin_installed('bb_hardware/Rmcs2303Base')
    assert bringup.plugin_installed('mock_components/GenericSystem')
    assert not bringup.plugin_installed('bb_hardware/NoSuchPart')


def test_a_missing_driver_stops_the_launch_with_its_name():
    bringup = load()
    with open(ROBOT) as stream:
        robot = yaml.safe_load(stream)
    bringup.check_parts(robot, ALL_MOCK)
    bringup.check_parts(robot, {**ALL_MOCK, 'base': 'real'})
    robot['hardware']['arm'] = 'bb_hardware/NoSuchArm'
    with pytest.raises(RuntimeError, match='bb_hardware/NoSuchArm'):
        bringup.check_parts(robot, {**ALL_MOCK, 'arm': 'real'})
    robot['body']['arm'] = 'none'
    bringup.check_parts(robot, {**ALL_MOCK, 'arm': 'real'})  # no arm, nothing to drive
