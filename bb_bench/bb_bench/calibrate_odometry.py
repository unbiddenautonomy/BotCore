"""
Calibrate the wheel odometry against the lidar, on the simulated base or the real one.

    ros2 run bb_bench calibrate_odometry [--trials 3] [--distance 1.0] [--report FILE]

Put the robot on clear floor with at least distance + 0.6 m free ahead and room to turn,
facing something the lidar can see. Each trial drives forward, turns half round in two
quarter turns, drives back to the start and turns back, stopping between moves. Scan
matching measures each move, and the tool prints the wheel radius and wheel track to put
in robot.yaml, and the lidar's yaw and its distance from the turning point as checks of
the mounting. The ratios' spread over trials says whether more trials are worth it.

It drives through the command chain in auto mode, so the collision monitor still guards
the base. It exits 1 if a move could not be made or measured.
"""
import argparse
import json
import math
import sys

from bb_bench import base_check_logic, odometry_calibration, scan_match
from bb_bench.bench import BaseStuck, Bench, load_robot
from bb_bench.odometry_calibration import Move, relative
import rclpy
from rclpy.utilities import remove_ros_args

MAX_RMS = 0.03         # m: a worse scan match is not trusted
TURN_ROOM = 0.10       # m of room wanted round the turning footprint
AHEAD_ROOM = 0.30      # m of room wanted ahead of the footprint after the straight move


def measure(bench, kind, amount, mount, trial, log):
    before = bench.capture()
    if kind == 'straight':
        bench.drive_straight(amount)
    else:
        bench.turn(amount)
    after = bench.capture()
    odom = relative(before.odom, after.odom)
    guess = odometry_calibration.base_to_lidar(odom, mount)
    lidar, info = scan_match.match(before.points, after.points, guess)
    log.info(f'trial {trial} {kind} {amount:+.3f}: odometry '
             f'({odom[0]:+.4f}, {odom[1]:+.4f}, {math.degrees(odom[2]):+.2f} deg), lidar '
             f'({lidar[0]:+.4f}, {lidar[1]:+.4f}, {math.degrees(lidar[2]):+.2f} deg), '
             f'match rms {info["rms_m"] * 1000:.1f} mm over {info["pairs"]} points')
    return Move(kind, odom, lidar, trial, info)


def room_problems(bench, geometry, distance, mount):
    """Return what the lidar sees in the way of the sequence, as sentences."""
    points = base_check_logic.to_base(bench.capture().points, mount)
    length, width = geometry['footprint_length'], geometry['footprint_width']
    problems = []
    gap = base_check_logic.front_gap(points, length, width)
    if gap < distance + AHEAD_ROOM:
        problems.append(f'only {gap:.2f} m free ahead; the sequence needs '
                        f'{distance + AHEAD_ROOM:.2f} m')
    room = base_check_logic.turn_clearance(points, length, width)
    if room < TURN_ROOM:
        problems.append(f'something is {room:.2f} m from the footprint as it turns; '
                        f'it needs {TURN_ROOM:.2f} m')
    return problems


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0].strip())
    parser.add_argument('--trials', type=int, default=3)
    parser.add_argument('--distance', type=float, default=1.0, help='straight moves, m')
    parser.add_argument('--report', default='', help='write the result here as JSON')
    parser.add_argument('--robot-yaml', default='', help='robot.yaml, default the installed one')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    robot = load_robot(args.robot_yaml)
    geometry = robot['geometry']
    mount = (float(geometry['lidar_x']), 0.0, 0.0)
    rclpy.init()
    node = rclpy.create_node('calibrate_odometry')
    log = node.get_logger()
    bench = Bench(node, robot)
    moves, failures, give_back = [], [], None
    try:
        bench.wait_ready()
        problems = room_problems(bench, geometry, args.distance, mount)
        if problems:
            raise RuntimeError('not enough room: ' + '; '.join(problems))
        log.warning('the lidar cannot see behind the base: keep the floor behind it clear too')
        give_back = bench.take_auto()
        for trial in range(args.trials):
            for kind, amount in odometry_calibration.SEQUENCE:
                amount = args.distance if kind == 'straight' else amount
                try:
                    move = measure(bench, kind, amount, mount, trial, log)
                except (BaseStuck, ValueError) as error:
                    failures.append(f'trial {trial} {kind}: {error}')
                    log.error(failures[-1])
                    bench.stop()
                    raise RuntimeError('stopped: a move failed') from error
                if move.match['rms_m'] > MAX_RMS:
                    failures.append(f'trial {trial} {kind}: scan match rms '
                                    f'{move.match["rms_m"]:.3f} m, left out')
                    log.error(failures[-1])
                    continue
                moves.append(move)
    except RuntimeError as error:
        failures.append(str(error))
        log.error(str(error))
    finally:
        bench.stop()
        if give_back is not None and give_back != bench.mode.control:
            bench.request_mode(give_back)

    result = {'failures': failures}
    if moves:
        result.update(odometry_calibration.solve(
            moves, float(geometry['wheel_radius']), float(geometry['wheel_track']),
            mount[0]))
        if result['mirrored_turns']:
            failures.append(f'{result["mirrored_turns"]} turns went the other way in the scans: '
                            'check lidar_driver.inverted and the wheels\' _reversed settings')
        result['robot_yaml'] = {
            'geometry.wheel_radius': result['wheel_radius'].get('now'),
            'geometry.wheel_track': result['wheel_track'].get('now'),
        }
        result['moves_measured'] = [
            {'trial': m.trial, 'kind': m.kind, 'odom': m.odom, 'lidar': m.lidar,
             'match_rms_m': m.match['rms_m']} for m in moves]
    text = json.dumps(result, indent=2)
    print(text)
    if args.report:
        with open(args.report, 'w') as stream:
            stream.write(text + '\n')
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if failures or not moves else 0)
