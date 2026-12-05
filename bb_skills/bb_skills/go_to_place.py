"""
The GoToPlace skill: drive to a named place with Nav2.

Phases: lookup (GetPlace), then drive (NavigateToPose). When motion enable drops
it cancels the Nav2 goal and holds; when enable returns it sends the goal again,
so Nav2 replans from where the base is. After 30 s without motion enable it
returns SAFETY_STOP.

Codes: SUCCESS, NOT_FOUND (no such place), UNREACHABLE (no path, such as a
place in a keep-out zone), BLOCKED (Nav2 could not follow its path), TIMEOUT
(over budget), PREEMPTED (cancelled), SAFETY_STOP, UNSUPPORTED (Nav2 is not
running on this robot) and FAULT (world memory or Nav2 misbehaved).
"""
import threading
import time

from action_msgs.msg import GoalStatus
from bb_interfaces.action import GoToPlace
from bb_interfaces.msg import SkillCode
from bb_interfaces.srv import GetPlace
from bb_skills.go_to_place_logic import code_for_nav_failure, PauseClock
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool

POLL = 0.05  # s between checks while a goal runs.


def _cancel_when_accepted(future):
    handle = future.result()
    if handle is not None and handle.accepted:
        handle.cancel_goal_async()


class GoToPlaceServer(Node):

    def __init__(self):
        super().__init__('go_to_place')
        # Read again at each goal, so a test can shorten them.
        for name, default in (('pause_limit', 30.0), ('motion_enable_timeout', 0.2),
                              ('budget', 300.0), ('nav_wait', 2.0)):
            self.declare_parameter(name, default)
        group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._last_enable = None
        self.create_subscription(
            Bool, '/safety/motion_enable', self._on_enable, 10, callback_group=group)
        self._get_place = self.create_client(
            GetPlace, '/perceive/get_place', callback_group=group)
        self._nav = ActionClient(self, NavigateToPose, '/navigate_to_pose', callback_group=group)
        self._server = ActionServer(
            self, GoToPlace, '/act/go_to_place', self._execute,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT, callback_group=group)

    def _on_enable(self, msg):
        with self._lock:
            self._last_enable = (msg.data, time.monotonic())

    def _feed(self, clock):
        with self._lock:
            if self._last_enable is not None:
                clock.on_enable(*self._last_enable)

    def _wait(self, future, timeout):
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(POLL)
        return future.result() if future.done() else None

    def _execute(self, goal_handle):
        result = GoToPlace.Result()
        self._pause_limit = self.get_parameter('pause_limit').value
        self._enable_timeout = self.get_parameter('motion_enable_timeout').value
        self._budget = self.get_parameter('budget').value
        self._nav_wait = self.get_parameter('nav_wait').value

        def finish(code, detail):
            result.code, result.detail = code, detail
            if code == SkillCode.SUCCESS:
                goal_handle.succeed()
            elif code == SkillCode.PREEMPTED and goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            self.get_logger().info(f'go_to_place "{goal_handle.request.place}": {detail}')
            return result

        def feedback(phase, progress):
            goal_handle.publish_feedback(GoToPlace.Feedback(phase=phase, progress=progress))

        if not self._nav.wait_for_server(timeout_sec=self._nav_wait):
            return finish(SkillCode.UNSUPPORTED, 'navigation is not running on this robot')

        feedback('lookup', 0.0)
        if not self._get_place.wait_for_service(timeout_sec=2.0):
            return finish(SkillCode.FAULT, 'world memory is not answering')
        place = self._wait(self._get_place.call_async(
            GetPlace.Request(name=goal_handle.request.place)), 5.0)
        if place is None:
            return finish(SkillCode.FAULT, 'world memory did not answer in time')
        if place.code != SkillCode.SUCCESS:
            return finish(place.code, place.detail)
        return self._drive(goal_handle, place.place.pose, finish, feedback)

    def _drive(self, goal_handle, pose, finish, feedback):
        clock = PauseClock(self._enable_timeout, self._pause_limit)
        start = time.monotonic()
        sending = None     # Future of a NavigateToPose goal being sent.
        nav_goal = None    # Handle of the accepted goal.
        nav_result = None  # Future of its result.
        progress = {'initial': None, 'value': 0.0}

        def on_nav_feedback(msg):
            remaining = msg.feedback.distance_remaining
            if remaining > 0.0:
                if progress['initial'] is None:
                    progress['initial'] = remaining
                progress['value'] = max(0.0, min(1.0, 1.0 - remaining / progress['initial']))

        def stop_nav():
            nonlocal sending, nav_goal, nav_result
            if nav_goal is not None:
                nav_goal.cancel_goal_async()
            elif sending is not None:
                sending.add_done_callback(_cancel_when_accepted)
            sending = nav_goal = nav_result = None

        while rclpy.ok():
            now = time.monotonic()
            if goal_handle.is_cancel_requested:
                stop_nav()
                return finish(SkillCode.PREEMPTED, 'cancelled')
            if now - start > self._budget:
                stop_nav()
                return finish(SkillCode.TIMEOUT, f'not there after {self._budget:.0f} s')
            self._feed(clock)
            state = clock.step(now)
            if state == 'safety_stop':
                stop_nav()
                return finish(SkillCode.SAFETY_STOP,
                              f'motion enable was down for {self._pause_limit:.0f} s')
            if state == 'paused':
                if sending is not None or nav_goal is not None:
                    self.get_logger().info('motion enable dropped: holding')
                    stop_nav()
                feedback('paused', progress['value'])
            else:
                if sending is None and nav_goal is None:
                    pose.header.stamp = rclpy.time.Time().to_msg()  # Use the latest transform.
                    sending = self._nav.send_goal_async(
                        NavigateToPose.Goal(pose=pose), feedback_callback=on_nav_feedback)
                elif nav_goal is None and sending.done():
                    nav_goal = sending.result()
                    if not nav_goal.accepted:
                        return finish(SkillCode.FAULT, 'Nav2 refused the goal')
                    nav_result = nav_goal.get_result_async()
                elif nav_result is not None and nav_result.done():
                    outcome = nav_result.result()
                    if outcome.status == GoalStatus.STATUS_SUCCEEDED:
                        feedback('drive', 1.0)
                        return finish(SkillCode.SUCCESS, 'arrived')
                    if outcome.status == GoalStatus.STATUS_ABORTED:
                        return finish(*code_for_nav_failure(outcome.result.error_code))
                    return finish(
                        SkillCode.FAULT, f'Nav2 ended the goal (status {outcome.status})')
                feedback('drive', progress['value'])
            time.sleep(POLL)
        return finish(SkillCode.FAULT, 'shutting down')


def main():
    rclpy.init()
    node = GoToPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
