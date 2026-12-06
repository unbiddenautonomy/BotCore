"""
SetHeight, Stow and Perform: the arm and lift skills that need no perception.

/act/set_height moves the lift carriage to a preset from robot.yaml or to a
height of the arm base above the floor. /act/stow folds the arm into the stow
pose from robot.yaml, where every arm part is inside the footprint.
/act/perform plays a set routine from robot.yaml, such as a dance, a wave or a
namaste: arm poses, turns of the base on the spot and pauses, from stow and back
to stow. bb_description/test/test_reach.py checks that each routine keeps the arm
inside the footprint. Turns go on /act/cmd_vel/skill, so the arbiter and the
collision monitor still decide what reaches the wheels, and they are measured on
/odom. A routine that is cancelled or paused for too long stops where it is.

Both are lists of phases run through the controllers' FollowJointTrajectory
actions. When motion enable drops or goes silent for 0.2 s, the skill cancels the
controller goal, so the controller holds where it is. When motion enable comes
back, the skill plans the rest of the move from where the joints are. After 30 s
without it the skill returns SAFETY_STOP. A body without the part returns
UNSUPPORTED.
"""
import math
import threading
import time

from bb_interfaces.action import Perform, SetHeight, Stow
from bb_interfaces.msg import SkillCode
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
LIFT_JOINTS = ['lift_joint']
TICK = 0.05             # s between checks while a skill runs
LIFT_TOLERANCE = 0.005  # m
ARM_TOLERANCE = 0.02    # rad
MIN_DURATION = 1.0      # s for any move, so short moves stay gentle
TURN_TOLERANCE = 0.03   # rad
TURN_SLOWDOWN = 0.3     # rad before the end of a turn where the speed starts to drop
TURN_MIN_SPEED = 0.1    # rad/s, so a turn always finishes
TURN_ALLOWANCE = 3.0    # a turn may take this many times its time at full speed


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def duration_msg(seconds):
    whole = int(seconds)
    return Duration(sec=whole, nanosec=int((seconds - whole) * 1e9))


class Outcome(Exception):
    """Ends a skill with a result code."""

    def __init__(self, code, detail):
        super().__init__(detail)
        self.code = code
        self.detail = detail


class ArmSkills(Node):

    def __init__(self):
        super().__init__('arm_skills')
        robot_yaml = self.declare_parameter('robot_yaml', '').value
        self.pause_limit = self.declare_parameter('pause_limit', 30.0).value
        self.enable_timeout = self.declare_parameter('motion_enable_timeout', 0.2).value
        self.server_timeout = self.declare_parameter('controller_timeout', 5.0).value
        with open(robot_yaml) as stream:
            robot = yaml.safe_load(stream)
        self.has_arm = robot['body']['arm'] != 'none'
        self.has_lift = robot['body']['lift'] != 'none' and robot['capabilities']['has_lift']
        self.presets = {k: float(v) for k, v in robot.get('height_presets', {}).items()}
        self.travel = float(robot['geometry']['lift_travel'])
        self.base_height = float(robot['geometry']['arm_base_min_height'])
        self.lift_speed = float(robot['limits']['lift_max_speed'])
        self.arm_speed = float(robot['limits']['arm_max_joint_speed'])
        self.stow_pose = [float(v) for v in robot['arm_poses']['stow']]
        self.routines = robot.get('routines') or {}
        self.turn_speed = min(self.declare_parameter('turn_speed', 0.4).value,
                              float(robot['limits']['base_max_turn']))

        self._lock = threading.Lock()
        self._positions = {}
        self._enabled = False
        self._enabled_at = 0.0
        self._active = {}         # server name -> goal handle, to preempt an older goal
        self._preempted = set()   # ids of goals replaced by a newer goal on the same server
        self._yaw = None          # base heading from /odom

        group = ReentrantCallbackGroup()
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10,
                                 callback_group=group)
        self.create_subscription(Bool, '/safety/motion_enable', self._on_enable, 10,
                                 callback_group=group)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10, callback_group=group)
        self.cmd_pub = self.create_publisher(TwistStamped, '/act/cmd_vel/skill', 10)
        self.lift_client = ActionClient(
            self, FollowJointTrajectory, '/lift_controller/follow_joint_trajectory',
            callback_group=group)
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory',
            callback_group=group)
        self.controller_names = {
            id(self.lift_client): '/lift_controller/follow_joint_trajectory',
            id(self.arm_client): '/arm_controller/follow_joint_trajectory'}
        self._servers = []
        for name, action, execute in (('/act/set_height', SetHeight, self._set_height),
                                      ('/act/stow', Stow, self._stow),
                                      ('/act/perform', Perform, self._perform)):
            self._servers.append(ActionServer(
                self, action, name, execute_callback=execute, callback_group=group,
                goal_callback=lambda _: GoalResponse.ACCEPT,
                handle_accepted_callback=self._make_accept(name),
                cancel_callback=lambda _: CancelResponse.ACCEPT))
        self.get_logger().info(
            f'serving /act/set_height (lift: {self.has_lift}), /act/stow (arm: {self.has_arm}) '
            f'and /act/perform ({", ".join(sorted(self.routines)) or "no routines"})')

    # ----- inputs -----

    def _on_joints(self, msg):
        with self._lock:
            self._positions.update(zip(msg.name, msg.position))

    def _on_enable(self, msg):
        with self._lock:
            self._enabled = msg.data
            self._enabled_at = time.monotonic()

    def _on_odom(self, msg):
        with self._lock:
            self._yaw = yaw_of(msg.pose.pose.orientation)

    def yaw(self):
        with self._lock:
            return self._yaw

    def motion_enabled(self):
        with self._lock:
            return self._enabled and time.monotonic() - self._enabled_at < self.enable_timeout

    def positions(self, joints):
        with self._lock:
            if not all(j in self._positions for j in joints):
                return None
            return [self._positions[j] for j in joints]

    def _make_accept(self, name):
        def accept(goal_handle):
            with self._lock:
                older = self._active.get(name)
                self._active[name] = goal_handle
                if older is not None and older.is_active:
                    self._preempted.add(bytes(older.goal_id.uuid))
            goal_handle.execute()
        return accept

    # ----- skills -----

    def _set_height(self, goal_handle):
        goal = goal_handle.request
        if not self.has_lift:
            return self._finish(goal_handle, SetHeight.Result(), SkillCode.UNSUPPORTED,
                                'this body has no lift')
        if goal.preset:
            if goal.preset not in self.presets:
                return self._finish(
                    goal_handle, SetHeight.Result(), SkillCode.NOT_FOUND,
                    f'no height preset "{goal.preset}"; known: {sorted(self.presets)}')
            target, label = self.presets[goal.preset], f'preset {goal.preset}'
        else:
            target, label = goal.height_m - self.base_height, f'{goal.height_m:.3f} m'
        if not -1e-6 <= target <= self.travel + 1e-6:
            return self._finish(
                goal_handle, SetHeight.Result(), SkillCode.UNREACHABLE,
                f'{label} needs the carriage at {target:.3f} m; travel is 0 to {self.travel} m')
        target = min(max(target, 0.0), self.travel)
        return self._run(goal_handle, SetHeight, [
            ('lift', self.lift_client, LIFT_JOINTS, [target], self.lift_speed, LIFT_TOLERANCE),
        ], f'carriage at {target:.3f} m ({label})')

    def _stow(self, goal_handle):
        if not self.has_arm:
            return self._finish(goal_handle, Stow.Result(), SkillCode.UNSUPPORTED,
                                'this body has no arm')
        return self._run(goal_handle, Stow, [
            ('fold', self.arm_client, ARM_JOINTS, self.stow_pose, self.arm_speed,
             ARM_TOLERANCE),
        ], 'arm stowed inside the footprint')

    def _perform(self, goal_handle):
        name = goal_handle.request.routine
        routine = self.routines.get(name)
        if not routine:
            return self._finish(goal_handle, Perform.Result(), SkillCode.NOT_FOUND,
                                f'no routine "{name}"; known: {sorted(self.routines)}')
        if not self.has_arm:
            return self._finish(goal_handle, Perform.Result(), SkillCode.UNSUPPORTED,
                                'this body has no arm')
        stow = {'arm': self.stow_pose}
        steps = [stow] + list(routine) + [stow]
        result = Perform.Result()
        try:
            for index, step in enumerate(steps):
                label = f'{name}: step {index + 1} of {len(steps)}'
                if 'arm' in step:
                    self._run_phase(goal_handle, Perform, index, len(steps), label,
                                    self.arm_client, ARM_JOINTS,
                                    [float(v) for v in step['arm']], self.arm_speed,
                                    ARM_TOLERANCE)
                elif 'turn' in step:
                    self._turn_phase(goal_handle, index, len(steps), label,
                                     float(step['turn']))
                elif 'hold' in step:
                    self._hold_phase(goal_handle, label, float(step['hold']))
                else:
                    raise Outcome(SkillCode.FAULT, f'{label}: unknown step {step}')
        except Outcome as outcome:
            return self._finish(goal_handle, result, outcome.code, outcome.detail)
        return self._finish(goal_handle, result, SkillCode.SUCCESS, f'{name} done')

    def _turn_phase(self, goal_handle, index, count, name, angle):
        """Turn the base on the spot by angle (rad, + to the left), measured on /odom."""
        if self.yaw() is None:
            raise Outcome(SkillCode.FAULT, f'{name}: no /odom to measure the turn')
        last = self.yaw()
        turned = 0.0
        budget = TURN_ALLOWANCE * abs(angle) / self.turn_speed + 2.0
        moving_time = 0.0
        paused_since = None
        feedback = Perform.Feedback()
        try:
            while True:
                if goal_handle.is_cancel_requested or self._was_preempted(goal_handle):
                    raise Outcome(SkillCode.PREEMPTED, f'{name} cancelled')
                now = self.yaw()
                turned += wrap(now - last)
                last = now
                remaining = angle - turned
                if abs(remaining) <= TURN_TOLERANCE:
                    return
                if not self.motion_enabled():
                    self._send_turn(0.0)
                    paused_since = paused_since or time.monotonic()
                    if time.monotonic() - paused_since >= self.pause_limit:
                        raise Outcome(SkillCode.SAFETY_STOP,
                                      f'motion enable stayed off for {self.pause_limit:.0f} s '
                                      f'during {name}')
                    feedback.phase = f'{name}: paused'
                    goal_handle.publish_feedback(feedback)
                    time.sleep(TICK)
                    continue
                paused_since = None
                moving_time += TICK
                if moving_time > budget:
                    raise Outcome(SkillCode.BLOCKED,
                                  f'{name}: turned {turned:.2f} of {angle:.2f} rad in '
                                  f'{budget:.0f} s; something may be in the way')
                speed = max(TURN_MIN_SPEED,
                            self.turn_speed * min(1.0, abs(remaining) / TURN_SLOWDOWN))
                self._send_turn(math.copysign(speed, remaining))
                feedback.phase = name
                feedback.progress = float(
                    (index + min(1.0, abs(turned) / max(abs(angle), 1e-9))) / count)
                goal_handle.publish_feedback(feedback)
                time.sleep(TICK)
        finally:
            self._send_turn(0.0)

    def _send_turn(self, speed):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.angular.z = float(speed)
        self.cmd_pub.publish(msg)

    def _hold_phase(self, goal_handle, name, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if goal_handle.is_cancel_requested or self._was_preempted(goal_handle):
                raise Outcome(SkillCode.PREEMPTED, f'{name} cancelled')
            time.sleep(TICK)

    # ----- the phase runner -----

    def _finish(self, goal_handle, result, code, detail):
        result.code, result.detail = code, detail
        if code == SkillCode.SUCCESS:
            goal_handle.succeed()
        elif code == SkillCode.PREEMPTED and goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        # rclpy ties a severity to each logging call site, so each level gets its own call.
        if code == SkillCode.SUCCESS:
            self.get_logger().info(detail)
        else:
            self.get_logger().warning(f'{detail} (code {code})')
        return result

    def _run(self, goal_handle, action, phases, success_detail):
        result = action.Result()
        try:
            for index, phase in enumerate(phases):
                self._run_phase(goal_handle, action, index, len(phases), *phase)
        except Outcome as outcome:
            return self._finish(goal_handle, result, outcome.code, outcome.detail)
        return self._finish(goal_handle, result, SkillCode.SUCCESS, success_detail)

    def _run_phase(self, goal_handle, action, index, count, name, client, joints, target,
                   speed, tolerance):
        controller = self.controller_names[id(client)]
        if not client.wait_for_server(timeout_sec=self.server_timeout):
            raise Outcome(SkillCode.FAULT, f'{controller} is not running')
        start = self.positions(joints)
        if start is None:
            raise Outcome(SkillCode.FAULT, f'no joint states for {joints}')
        total = max(max(abs(t - s) for s, t in zip(start, target)), 1e-9)
        controller_goal = None
        paused_since = None
        feedback = action.Feedback()

        while True:
            if goal_handle.is_cancel_requested or self._was_preempted(goal_handle):
                self._cancel(controller_goal)
                raise Outcome(SkillCode.PREEMPTED, f'{name} cancelled')

            if not self.motion_enabled():
                if controller_goal is not None:
                    self._cancel(controller_goal)  # the controller holds where it is
                    controller_goal = None
                paused_since = paused_since or time.monotonic()
                if time.monotonic() - paused_since >= self.pause_limit:
                    raise Outcome(SkillCode.SAFETY_STOP,
                                  f'motion enable stayed off for {self.pause_limit:.0f} s '
                                  f'during {name}')
                feedback.phase = f'{name}: paused'
                goal_handle.publish_feedback(feedback)
                time.sleep(TICK)
                continue
            paused_since = None

            now = self.positions(joints)
            remaining = max(abs(t - p) for p, t in zip(now, target))
            if controller_goal is None:
                if remaining <= tolerance:
                    return
                controller_goal = self._send(client, joints, now, target, speed)
                if controller_goal is None:
                    raise Outcome(SkillCode.FAULT, f'{controller} refused the {name} goal')
            elif controller_goal[1].done():
                wrapped = controller_goal[1].result()
                code = wrapped.result.error_code
                if code != FollowJointTrajectory.Result.SUCCESSFUL:
                    raise Outcome(SkillCode.FAULT, f'{name}: controller error {code} '
                                  f'{wrapped.result.error_string}')
                if remaining <= tolerance:
                    return
                controller_goal = None  # ended short of the target: send the rest

            feedback.phase = name
            feedback.progress = float((index + min(1.0, 1.0 - remaining / total)) / count)
            goal_handle.publish_feedback(feedback)
            time.sleep(TICK)

    def _send(self, client, joints, start, target, speed):
        seconds = max(MIN_DURATION, max(abs(t - s) for s, t in zip(start, target)) / speed)
        trajectory = JointTrajectory(joint_names=list(joints))
        trajectory.points = [JointTrajectoryPoint(
            positions=list(target), velocities=[0.0] * len(joints),
            time_from_start=duration_msg(seconds))]
        # A controller that is still being activated refuses goals for a moment, so a
        # refusal is retried until controller_timeout runs out.
        end = time.monotonic() + self.server_timeout
        while time.monotonic() < end:
            future = client.send_goal_async(FollowJointTrajectory.Goal(trajectory=trajectory))
            while not future.done() and time.monotonic() < end:
                time.sleep(0.01)
            if future.done() and future.result().accepted:
                handle = future.result()
                return handle, handle.get_result_async()
            time.sleep(0.2)
        return None

    def _cancel(self, controller_goal):
        """Cancel a running controller goal; the controller then holds its position."""
        if controller_goal is not None and not controller_goal[1].done():
            controller_goal[0].cancel_goal_async()

    def _was_preempted(self, goal_handle):
        with self._lock:
            return bytes(goal_handle.goal_id.uuid) in self._preempted


def main():
    rclpy.init()
    node = ArmSkills()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
