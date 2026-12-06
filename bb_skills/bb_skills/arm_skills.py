"""
SetHeight and Stow: the arm and lift skills that need no perception.

/act/set_height moves the lift carriage to a preset from robot.yaml or to a
height of the arm base above the floor. /act/stow folds the arm into the stow
pose from robot.yaml, where every arm part is inside the footprint.

Both are lists of phases run through the controllers' FollowJointTrajectory
actions. When motion enable drops or goes silent for 0.2 s, the skill cancels the
controller goal, so the controller holds where it is. When motion enable comes
back, the skill plans the rest of the move from where the joints are. After 30 s
without it the skill returns SAFETY_STOP. A body without the part returns
UNSUPPORTED.
"""
import threading
import time

from bb_interfaces.action import SetHeight, Stow
from bb_interfaces.msg import SkillCode
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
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
CANCEL_WAIT = 1.0       # s to wait for a controller to accept a cancel, and so hold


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

        self._lock = threading.Lock()
        self._positions = {}
        self._enabled = False
        self._enabled_at = 0.0
        self._active = {}         # server name -> goal handle, to preempt an older goal
        self._preempted = set()   # ids of goals replaced by a newer goal on the same server

        group = ReentrantCallbackGroup()
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10,
                                 callback_group=group)
        self.create_subscription(Bool, '/safety/motion_enable', self._on_enable, 10,
                                 callback_group=group)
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
                                      ('/act/stow', Stow, self._stow)):
            self._servers.append(ActionServer(
                self, action, name, execute_callback=execute, callback_group=group,
                goal_callback=lambda _: GoalResponse.ACCEPT,
                handle_accepted_callback=self._make_accept(name),
                cancel_callback=lambda _: CancelResponse.ACCEPT))
        self.get_logger().info(
            f'serving /act/set_height (lift: {self.has_lift}) and /act/stow (arm: {self.has_arm})')

    # ----- inputs -----

    def _on_joints(self, msg):
        with self._lock:
            self._positions.update(zip(msg.name, msg.position))

    def _on_enable(self, msg):
        with self._lock:
            self._enabled = msg.data
            self._enabled_at = time.monotonic()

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
        """
        Cancel a running controller goal; the controller then holds its position.

        Returns once the controller has accepted the cancel, so that a skill that then
        reports itself paused is already holding still. Reporting straight away let the
        lift creep on for up to 0.2 s after "paused" on a busy computer.
        """
        if controller_goal is None or controller_goal[1].done():
            return
        future = controller_goal[0].cancel_goal_async()
        end = time.monotonic() + CANCEL_WAIT
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        if not future.done():
            self.get_logger().warn('the controller did not answer a cancel within '
                                   f'{CANCEL_WAIT:.1f} s')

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
