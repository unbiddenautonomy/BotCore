"""
Acceptance checks for the base, on the simulated base or the real one.

    ros2 run bb_bench base_checks [--estop auto|sim|operator|skip] [--report FILE]

Put the robot on clear floor facing a wall 1.5 to 4 m away, with room to turn. In order:

1. turn limit: asks for twice base_max_turn each way; the wheels must reach the cap and
   not pass it;
2. speed limit: asks for twice base_max_speed ahead, the same way;
3. silence: stops sending mid-drive; the base must be at rest within 0.75 s, the
   arbiter's 0.25 s for a skill command and then 0.5 s from zero;
4. safety stop: drives, then the safety state goes to a stop while the commands carry
   on; the base must be at rest within 0.5 s of the bridge's first stop message. In the
   simulator the tool sets the mock safety bridge's state; on the robot a person presses
   the e-stop when asked, and resets it afterwards;
5. obstacle stop: drives at the wall; the collision monitor must stop the footprint
   3 to 15 cm from it. The base then backs off 0.3 m.

The marks are in base_check_logic. It writes every measurement and mark as JSON, and exits
1 if any check fails. Like the calibration, it drives through the command chain in auto
mode.
"""
import argparse
import json
import math
import sys
import time

from bb_bench import base_check_logic as logic
from bb_bench.bench import Bench, load_robot
from bb_interfaces.msg import SafetyState
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.utilities import remove_ros_args

MOCK_BRIDGE = '/mock_safety_bridge/set_parameters'
WALL_MAX = 4.0        # m: further than this, the obstacle stop would take too long
AHEAD_MIN = 1.5       # m of free floor wanted ahead at the start
TURN_ROOM = 0.10      # m round the turning footprint


def record(bench, seconds, linear, angular):
    """Send a command for seconds, recording the wheels' speeds. Return the start time."""
    bench.speed_log.clear()
    bench.recording = True
    start = time.monotonic()
    while time.monotonic() - start < seconds:
        rclpy.spin_once(bench.node, timeout_sec=0.01)
        if bench.send_due():
            bench.send(linear, angular)
    return start


def turn_limit(bench, cap):
    heading = bench.odom[2]
    peaks, reach = [], []
    for sign in (1.0, -1.0):
        start = record(bench, 3.0, 0.0, sign * 2.0 * cap)
        bench.recording = False
        peaks.append(logic.peak(bench.speed_log, 2))
        reach.append(logic.time_to_reach(bench.speed_log, 2, logic.REACH * cap, start))
        bench.settle()
    bench.turn(math.remainder(heading - bench.odom[2], 2.0 * math.pi))
    return logic.limit_check('turn limit', peaks, cap, reach)


def speed_limit_and_silence(bench, cap):
    start = record(bench, 2.5, 2.0 * cap, 0.0)
    silent_from = bench.sent_at
    # No more commands: the arbiter's skill source lapses and the chain sends zero.
    while time.monotonic() - silent_from < 2.0:
        rclpy.spin_once(bench.node, timeout_sec=0.01)
    bench.recording = False
    log = bench.speed_log
    speed = logic.limit_check('speed limit', [logic.peak(log, 1)], cap,
                              [logic.time_to_reach(log, 1, logic.REACH * cap, start)])
    silence = logic.rest_check('silence to rest', logic.time_to_rest(log, silent_from),
                               logic.SKILL_LAPSE + logic.REST_LIMIT)
    bench.settle()
    return [speed, silence]


def set_mock_state(bench, client, state):
    request = SetParameters.Request(parameters=[Parameter(
        name='state', value=ParameterValue(type=ParameterType.PARAMETER_INTEGER,
                                           integer_value=int(state)))])
    future = client.call_async(request)
    rclpy.spin_until_future_complete(bench.node, future, timeout_sec=5.0)
    if not future.done():
        raise RuntimeError('the mock safety bridge did not answer')


def safety_stop(bench, cap, mode):
    client = None
    if mode == 'sim':
        client = bench.node.create_client(SetParameters, MOCK_BRIDGE)
        client.wait_for_service(timeout_sec=5.0)
    else:
        input('Safety stop check: the base will drive slowly ahead. Have a hand on the '
              'e-stop, press Enter, then press the e-stop as soon as the base moves. ')
    bench.safety_log.clear()
    start = record(bench, 1.5, cap, 0.0)
    if client is not None:
        set_mock_state(bench, client, SafetyState.STATE_ESTOP)
    # Keep commanding, as a skill that has not noticed would: the chain must stop anyway.
    deadline = time.monotonic() + (3.0 if client is not None else 6.0)
    while time.monotonic() < deadline:
        rclpy.spin_once(bench.node, timeout_sec=0.01)
        if bench.send_due():
            bench.send(cap, 0.0)
    bench.recording = False
    stops = [t for t, state in bench.safety_log if t >= start and state != SafetyState.STATE_RUN]
    seconds = logic.time_to_rest(bench.speed_log, stops[0]) if stops else None
    result = logic.rest_check('safety stop to rest', seconds)
    result['stop_seen'] = bool(stops)
    bench.stop()
    if client is not None:
        set_mock_state(bench, client, SafetyState.STATE_RUN)
    else:
        input('Release and reset the e-stop, then press Enter. ')
    if not bench.spin_for(10.0, lambda: bench.safety and bench.safety[1] == SafetyState.STATE_RUN):
        raise RuntimeError('the safety state did not return to RUN')
    bench.settle()
    return result


def obstacle_stop(bench, cap, geometry, mount):
    """Drive at the wall until the base has been still for 1.5 s, then measure the gap."""
    start = time.monotonic()
    still_since, stopped = None, False
    while time.monotonic() - start < 90.0:
        rclpy.spin_once(bench.node, timeout_sec=0.01)
        if bench.send_due():
            bench.send(cap, 0.0)
        now = time.monotonic()
        if now - start < 2.0 or abs(bench.speed[0]) >= logic.REST_SPEED / 2.0:
            still_since = None
        elif still_since is None:
            still_since = now
        elif now - still_since > 1.5:
            stopped = True
            break
    points = logic.to_base(bench.capture().points, mount)
    result = logic.gap_check(logic.front_gap(
        points, geometry['footprint_length'], geometry['footprint_width']))
    result['stopped'] = stopped
    result['pass'] = result['pass'] and stopped
    bench.drive_straight(-0.3, speed=0.05)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0].strip())
    parser.add_argument('--estop', default='auto', choices=['auto', 'sim', 'operator', 'skip'])
    parser.add_argument('--report', default='', help='write the result here as JSON')
    parser.add_argument('--robot-yaml', default='', help='robot.yaml, default the installed one')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    robot = load_robot(args.robot_yaml)
    geometry, limits = robot['geometry'], robot['limits']
    mount = (float(geometry['lidar_x']), 0.0, 0.0)
    rclpy.init()
    node = rclpy.create_node('base_checks')
    log = node.get_logger()
    bench = Bench(node, robot)
    checks, failures, give_back = [], [], None
    try:
        bench.wait_ready()
        estop = args.estop
        if estop == 'auto':
            estop = 'sim' if node.create_client(
                SetParameters, MOCK_BRIDGE).wait_for_service(timeout_sec=2.0) else 'operator'
        points = logic.to_base(bench.capture().points, mount)
        ahead = logic.front_gap(points, geometry['footprint_length'], geometry['footprint_width'])
        room = logic.turn_clearance(points, geometry['footprint_length'],
                                    geometry['footprint_width'])
        if not AHEAD_MIN <= ahead <= WALL_MAX or room < TURN_ROOM:
            raise RuntimeError(
                f'place the robot facing a wall {AHEAD_MIN} to {WALL_MAX} m ahead with room to '
                f'turn: the wall is {ahead:.2f} m ahead and the turn has {room:.2f} m')
        give_back = bench.take_auto()
        speed_cap, turn_cap = float(limits['base_max_speed']), float(limits['base_max_turn'])
        checks.append(turn_limit(bench, turn_cap))
        checks += speed_limit_and_silence(bench, speed_cap)
        if estop != 'skip':
            checks.append(safety_stop(bench, speed_cap, estop))
        checks.append(obstacle_stop(bench, speed_cap, geometry, mount))
    except RuntimeError as error:
        failures.append(str(error))
        log.error(str(error))
    finally:
        bench.stop()
        if give_back is not None and give_back != bench.mode.control:
            bench.request_mode(give_back)
    for check in checks:
        log.info(f'{check["check"]}: {"pass" if check["pass"] else "FAIL"} {check}')
    failures += [f'{c["check"]} failed' for c in checks if not c['pass']]
    text = json.dumps({'checks': checks, 'failures': failures}, indent=2)
    print(text)
    if args.report:
        with open(args.report, 'w') as stream:
            stream.write(text + '\n')
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(1 if failures or not checks else 0)
