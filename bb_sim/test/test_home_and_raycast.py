"""The simulated home must show each sensor only what is at that sensor's height."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from bb_sim import raycast
from bb_sim.home import Home
from bb_sim.sdf_export import to_sdf
import numpy as np
import pytest

HOME = Home.load(Path(__file__).resolve().parents[1] / 'homes' / 'sample_home.yaml')
LIDAR_HEIGHT = 0.27


def test_ray_hits_a_wall_square_on():
    wall = np.array([[2.0, -1.0, 2.0, 1.0]])
    ranges = raycast.cast((0.0, 0.0), [0.0, 0.4, math.pi], wall, 10.0)
    assert ranges[0] == pytest.approx(2.0)
    assert ranges[1] == pytest.approx(2.0 / math.cos(0.4))
    assert math.isinf(ranges[2])


def test_ray_respects_max_range_and_nearest_hit():
    walls = np.array([[5.0, -1.0, 5.0, 1.0], [3.0, -1.0, 3.0, 1.0]])
    assert raycast.cast((0.0, 0.0), [0.0], walls, 10.0)[0] == pytest.approx(3.0)
    assert math.isinf(raycast.cast((0.0, 0.0), [0.0], walls, 2.0)[0])
    assert math.isinf(raycast.cast((0.0, 0.0), [0.0], np.zeros((0, 4)), 10.0)[0])


def test_table_top_is_above_the_lidar_slice():
    # Stand under the long edge of the table and look across it, between the legs.
    origin, heading = (5.6, 1.9), math.pi / 2
    at_lidar = raycast.cast(origin, [heading], HOME.segments_at(LIDAR_HEIGHT), 12.0)[0]
    at_top = raycast.cast(origin, [heading], HOME.segments_at(0.72), 12.0)[0]
    assert at_lidar == pytest.approx(4.0 - 1.9), 'the lidar should see through to the wall'
    assert at_top == pytest.approx(2.5 - 1.9), 'a ranger at table height must see the edge'


def test_ranger_cone_sees_the_chair_seat_only_at_seat_height():
    origin, heading, fov = (5.6, 1.5), math.pi / 2, math.radians(25.0)
    seat = raycast.cone(origin, heading, fov, HOME.segments_at(0.44), 1.2)
    assert seat == pytest.approx(1.99 - 1.5, abs=0.01)
    assert math.isinf(raycast.cone(origin, heading, fov, HOME.segments_at(0.60), 1.2))


def test_start_and_places_are_inside_the_walls():
    xs = [x for wall in HOME.walls for x in (wall[0], wall[2])]
    ys = [y for wall in HOME.walls for y in (wall[1], wall[3])]
    for x, y, _ in [HOME.start_pose, *HOME.places.values()]:
        assert min(xs) < x < max(xs) and min(ys) < y < max(ys)


def test_export_to_gazebo_world():
    sdf = ET.fromstring(ET.tostring(to_sdf(HOME)))
    models = sdf.findall('world/model')
    assert len(models) == len(HOME.walls) + len(HOME.boxes)
    top = sdf.find("world/model[@name='table_top']")
    assert top.find('pose').text.split()[2] == '0.7200'
    assert top.find('link/collision/geometry/box/size').text == '1.2000 0.8000 0.0400'
