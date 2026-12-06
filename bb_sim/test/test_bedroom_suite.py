"""The bedroom suite home: its places and tour fit the robot, and the map scoring works."""
import math
from pathlib import Path

from bb_sim import map_compare, map_export, tour
from bb_sim.home import footprint, Home, read_home
import numpy as np
import pytest
import yaml

PATH = Path(__file__).resolve().parents[1] / 'homes' / 'bedroom_suite.yaml'
HOME = Home.load(PATH)
ROBOT = Path(__file__).resolve().parents[2] / 'bb_description' / 'config' / 'robot.yaml'
GEOMETRY = yaml.safe_load(ROBOT.read_text())['geometry']
LENGTH, WIDTH = GEOMETRY['footprint_length'], GEOMETRY['footprint_width']
LIDAR_HEIGHT = GEOMETRY['lidar_height']
GAP = 0.05       # m the footprint keeps from every shape while driving
TURN_GAP = 0.06  # m while turning on the spot: the collision monitor's margin


def in_keepout(points):
    points = np.asarray(points, dtype=float)
    return any(map_export.inside_polygon(points[:, 0], points[:, 1], zone['polygon']).any()
               for zone in HOME.keepout)


def test_places_are_clear_and_outside_the_shower():
    for name, pose in HOME.places.items():
        corners = footprint(pose, LENGTH, WIDTH)
        gap, nearest = HOME.clearance(corners)
        assert gap >= GAP, f'{name} is {gap:.3f} m from {nearest}'
        assert not in_keepout(corners), name


def test_every_tour_leg_and_turn_is_clear():
    stops = tour.load_tour(PATH)
    points = [HOME.start_pose[:2], *(stop[:2] for stop in stops)]
    assert math.dist(points[0], points[-1]) < 0.1, 'the tour ends where it starts'
    facings = []
    for a, b, (*_, reverse) in zip(points, points[1:], stops):
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        facings.append(heading + (math.pi if reverse else 0.0))
        for t in np.linspace(0.0, 1.0, int(math.dist(a, b) / 0.05) + 2):
            pose = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), heading)
            corners = footprint(pose, LENGTH, WIDTH)
            gap, nearest = HOME.clearance(corners)
            assert gap >= GAP, f'leg {a} -> {b} passes {gap:.3f} m from {nearest}'
            assert not in_keepout(corners), f'leg {a} -> {b} enters a keep-out zone'
    # Each turn on the spot sweeps from the heading it arrived on to the next leg's, and
    # keeps the collision monitor's margin, wherever within reach of the waypoint it stops.
    for point, before, after in zip(points[1:], facings, facings[1:]):
        turn = tour.wrap(after - before)
        if abs(turn) <= tour.AIM:
            continue
        for yaw in before + np.linspace(0.0, turn, 13):
            for dx, dy in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)):
                spot = (point[0] + dx * tour.REACHED, point[1] + dy * tour.REACHED, yaw)
                gap, nearest = HOME.clearance(footprint(spot, LENGTH, WIDTH))
                assert gap >= TURN_GAP, f'turning at {point} comes {gap:.3f} m from {nearest}'


def test_steering_follows_the_tour_without_touching_anything():
    """
    Steer the tour with a perfect base, keeping the collision monitor's margin throughout.

    The robot stops up to REACHED short of each waypoint, so at a corner it starts the next
    leg that far to one side of it, and must find the leg before the next narrow gap.
    """
    pose, dt, elapsed = HOME.start_pose, 0.05, 0.0
    start = HOME.start_pose[:2]
    for *target, reverse in tour.load_tour(PATH):
        while math.dist(pose[:2], target) >= tour.REACHED:
            linear, angular = tour.command(pose, target, reverse, start)
            pose = (pose[0] + linear * math.cos(pose[2]) * dt,
                    pose[1] + linear * math.sin(pose[2]) * dt, pose[2] + angular * dt)
            elapsed += dt
            assert elapsed < 900.0, f'stuck short of {target} at {pose}'
            gap, nearest = HOME.clearance(footprint(pose, LENGTH, WIDTH))
            assert gap >= TURN_GAP, f'{gap:.3f} m from {nearest} at {pose} towards {target}'
        start = target


def test_the_lidar_sees_under_the_floating_furniture():
    at_lidar = {box['name'] for box in HOME.boxes if box['z'][0] <= LIDAR_HEIGHT <= box['z'][1]}
    assert 'bed_plinth' in at_lidar
    assert not at_lidar & {'bed', 'bench', 'tv_unit_front', 'tv_unit_back', 'bedside_table'}


def test_compare_scores_a_perfect_and_a_shifted_map():
    truth = map_compare.truth_cells(HOME, LIDAR_HEIGHT)
    perfect = map_compare.compare(truth, truth)
    assert perfect['precision'] == 1.0 and perfect['coverage'] == 1.0
    shifted = map_compare.compare(truth + [0.25, 0.25], truth)
    assert shifted['precision'] < 0.5


def test_slam_cells_move_into_the_home_frame():
    # One occupied cell 1 m ahead of a robot that started facing north at (3, 5).
    grid = np.full((40, 40), -1)
    grid[20, 30] = 100
    points = map_compare.cells_in_home(grid, 0.05, (-0.525, -1.025), (3.0, 5.0, math.pi / 2))
    assert points[0] == pytest.approx([3.0, 6.0], abs=1e-9)


def test_overlay_png(tmp_path):
    truth = map_compare.truth_cells(HOME, LIDAR_HEIGHT)
    _, _, width, rows = map_export.grid_frame(HOME)
    grid = np.zeros((rows, width), dtype=int)
    image = map_compare.overlay(HOME, (grid, 0.05, (0.0, 0.0), (0.0, 0.0, 0.0)), truth,
                                [(3.0, 5.6), (3.5, 7.0)], scale=2)
    assert image.shape == (rows * 2, width * 2, 3)
    path = tmp_path / 'overlay.png'
    map_compare.write_png(str(path), image)
    assert path.read_bytes()[:8] == b'\x89PNG\r\n\x1a\n'


def steer_path():
    pose, path, start = HOME.start_pose, [HOME.start_pose], HOME.start_pose[:2]
    for *target, reverse in tour.load_tour(PATH):
        while math.dist(pose[:2], target) >= tour.REACHED:
            linear, angular = tour.command(pose, target, reverse, start)
            pose = (pose[0] + linear * math.cos(pose[2]) * 0.05,
                    pose[1] + linear * math.sin(pose[2]) * 0.05, pose[2] + angular * 0.05)
            path.append(pose)
        start = target
    return path


def test_areas_score_what_the_lidar_could_see_from_the_tour():
    visible = map_compare.visible_cells(
        HOME, LIDAR_HEIGHT, steer_path(), GEOMETRY['lidar_x'],
        math.radians(GEOMETRY['lidar_fov_deg']))
    truth = map_compare.truth_cells(HOME, LIDAR_HEIGHT)
    assert 0.3 * len(truth) < len(visible) < len(truth)
    data = yaml.safe_load(PATH.read_text())
    areas = map_compare.by_area(data['areas'], visible, visible)
    for name in data['tour_checks']['min_area_coverage']:
        assert areas[name]['true_cells'] > 20, name
        assert areas[name]['coverage'] == 1.0
    # A map that missed the dressing area fails there and nowhere else.
    dressing = map_export.inside_polygon(visible[:, 0], visible[:, 1], data['areas']['dressing'])
    areas = map_compare.by_area(data['areas'], visible[~dressing], visible)
    assert areas['dressing']['coverage'] < 0.2 and areas['bedroom']['coverage'] == 1.0


def test_places_move_into_the_slam_frame_and_back():
    start = HOME.start_pose
    local = map_compare.to_frame(start, HOME.places['fridge'])
    c, s = math.cos(start[2]), math.sin(start[2])
    back = (start[0] + c * local[0] - s * local[1], start[1] + s * local[0] + c * local[1])
    assert back == pytest.approx(HOME.places['fridge'][:2])
    assert map_compare.to_frame(start, start) == pytest.approx((0.0, 0.0, 0.0))


def test_clutter_extends_the_room_and_keeps_its_places_clear():
    clutter = Home.load(PATH.parent / 'bedroom_suite_clutter.yaml')
    assert len(clutter.boxes) > len(HOME.boxes)
    assert clutter.walls == HOME.walls and clutter.places == HOME.places
    visits = read_home(PATH.parent / 'bedroom_suite_clutter.yaml')['visits']
    for name in visits:
        gap, nearest = clutter.clearance(footprint(clutter.places[name], LENGTH, WIDTH))
        assert gap >= GAP, f'{name} is {gap:.3f} m from {nearest}'


def test_overhangs_go_into_the_nav_map_and_lidar_shapes_do_not():
    # An empty SLAM grid in the start frame, covering the bedroom.
    grid = np.zeros((200, 200), dtype=np.int16)
    origin = (-5.0, -5.0)
    out = map_compare.add_overhangs(grid, 0.05, origin, HOME.start_pose, HOME, LIDAR_HEIGHT, 1.22)

    def cell(x, y):
        local = map_compare.to_frame(HOME.start_pose, (x, y, 0.0))
        return out[int((local[1] - origin[1]) / 0.05), int((local[0] - origin[0]) / 0.05)]
    assert cell(2.7, 9.6) == 100      # the bed's edge, above its inset plinth
    assert cell(4.3, 9.1) == 100      # the TV bench
    assert cell(0.9, 5.5) == 100      # the window bench
    assert cell(3.5, 8.9) == 0        # the floor between the bed and the TV bench
    assert cell(5.47, 3.83) == 0      # the fridge stands on the floor: the lidar maps it
