"""The simulated home must show each sensor only what is at that sensor's height."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from bb_sim import map_export, raycast
from bb_sim.home import footprint, Home, polygon_gap
from bb_sim.sdf_export import to_sdf
import numpy as np
import pytest
import yaml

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


COURSE = Home.load(Path(__file__).resolve().parents[1] / 'homes' / 'obstacle_course.yaml')
FOV = math.radians(25.0)


def test_cone3d_places_a_seat_between_two_rows_well_only_from_afar():
    # Chair B's seat is at 0.43 to 0.47 m: between the rows at 0.36 and 0.54 m.
    # From afar the spread beam meets the seat's edge; up close it misses the edge
    # and meets the seat's underside or top well behind it.
    seat_y = 2.2 - 0.23
    for row_height in (0.36, 0.54):
        far = raycast.cone3d((5.0, seat_y - 0.8), row_height, math.pi / 2, FOV,
                             COURSE.prisms(), 1.2)
        near = raycast.cone3d((5.0, seat_y - 0.15), row_height, math.pi / 2, FOV,
                              COURSE.prisms(), 1.2)
        assert far == pytest.approx(0.8, abs=0.05)
        assert near > 0.15 + 0.1
    # A flat cone at either row sees only the legs, 8 cm behind the seat's edge.
    assert raycast.cone((5.0, seat_y - 0.8), math.pi / 2, FOV,
                        COURSE.segments_at(0.36), 1.2) > 0.85


def test_cone3d_sees_the_floor_and_a_table_underside():
    flat = (np.zeros((0, 4)), np.zeros((0, 2)), np.zeros((0, 8)))
    down = raycast.cone3d((0.0, 0.0), 0.1, 0.0, math.radians(40.0), flat, 2.0)
    assert down == pytest.approx(0.1 / math.sin(math.radians(20.0)), rel=0.01)
    # Under the table, looking up at the top from a sensor below it.
    up = raycast.cast3d((4.0, 5.0), 0.36, [0.0], [math.radians(60.0)], COURSE.prisms(), 2.0)
    assert up[0] == pytest.approx((0.70 - 0.36) / math.sin(math.radians(60.0)), rel=0.01)


def test_clearance_and_standoff():
    length, width = 0.56, 0.48
    pose = COURSE.standoff((4.0, 0.0), -math.pi / 2, length, width, 0.6)
    gap, nearest = COURSE.clearance(footprint(pose, length, width))
    assert gap == pytest.approx(0.6, abs=0.01)
    assert nearest == 'wall_0'
    touching = (4.0, 0.27, -math.pi / 2)
    assert COURSE.clearance(footprint(touching, length, width))[0] == 0.0
    assert polygon_gap([(0, 0), (1, 0), (1, 1), (0, 1)], [(2, 0), (2, 1)]) == pytest.approx(1.0)


def test_every_approach_starts_clear_and_meets_its_own_obstacle():
    length, width = 0.56, 0.48
    for name, (x, y, heading) in COURSE.approaches.items():
        for offset in (0.0, math.radians(30.0), -math.radians(30.0)):
            pose = COURSE.standoff((x, y), heading + offset, length, width, 0.6)
            while COURSE.clearance(footprint(pose, length, width))[0] > 0.0:
                pose = (pose[0] + 0.01 * math.cos(pose[2]),
                        pose[1] + 0.01 * math.sin(pose[2]), pose[2])
            hit = COURSE.clearance(footprint(pose, length, width))[1]
            expected = {'chair_leg': 'chair_a', 'chair_seat': 'chair_b', 'table_edge': 'table',
                        'open_drawer': 'open_drawer', 'wall': 'wall'}[name]
            assert hit.startswith(expected), (name, offset, hit)


def test_map_export_marks_walls_legs_and_keepout(tmp_path):
    grid = map_export.occupancy(COURSE, LIDAR_HEIGHT)
    origin_x, origin_y, width, height = map_export.grid_frame(COURSE)

    def cell(x, y):
        return grid[int((y - origin_y) / 0.05), int((x - origin_x) / 0.05)]
    assert cell(4.0, 0.0) and cell(7.6, 3.0) and cell(3.5, 4.7)  # wall, cabinet, table leg
    assert not cell(4.0, 5.0)  # the table top is above the lidar slice
    assert not cell(2.6, 3.4)
    mask = map_export.keepout_mask(COURSE)
    assert mask[int((5.5 - origin_y) / 0.05), int((0.8 - origin_x) / 0.05)]
    assert not mask[int((4.0 - origin_y) / 0.05), int((1.0 - origin_x) / 0.05)]
    map_yaml, mask_yaml = map_export.export(COURSE, str(tmp_path), LIDAR_HEIGHT)
    with open(map_yaml) as stream:
        meta = yaml.safe_load(stream)
    assert meta['origin'][:2] == [origin_x, origin_y]
    header = (tmp_path / 'map.pgm').read_bytes()[:20].split(b'\n')
    assert header[0] == b'P5' and header[1] == f'{width} {height}'.encode()


def test_map_export_draws_in_furniture_above_the_lidar_up_to_the_robot_height():
    origin_x, origin_y, _, _ = map_export.grid_frame(COURSE)
    grid = map_export.overhangs(COURSE, LIDAR_HEIGHT, 1.22)

    def cell(x, y):
        return grid[int((y - origin_y) / 0.05), int((x - origin_x) / 0.05)]
    assert cell(4.0, 5.0) and cell(7.4, 3.0)  # the table top and the open drawer
    assert not cell(4.0, 4.4) and not cell(4.0, 0.0)  # beside the table; walls are the lidar's
    assert not map_export.overhangs(COURSE, LIDAR_HEIGHT, 0.5)[
        int((5.0 - origin_y) / 0.05), int((4.0 - origin_x) / 0.05)]
