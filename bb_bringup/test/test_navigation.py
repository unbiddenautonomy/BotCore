"""
GoToPlace with Nav2 on the mock robot, in the obstacle course home, in autonomous mode.

Checks every code GoToPlace claims that the simulator can bring about: SUCCESS,
NOT_FOUND, UNREACHABLE (a place in a keep-out zone), PREEMPTED and SAFETY_STOP,
and that it holds while motion enable is down and carries on when it returns.
"""
import math
import os
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from bb_interfaces.action import GoToPlace
from bb_interfaces.msg import SafetyState, SkillCode
from bb_sim.home import Home
from geometry_msgs.msg import PoseStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient

HOME = os.path.join(get_package_share_directory('bb_sim'), 'homes', 'obstacle_course.yaml')
START_TIMEOUT = 120.0


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('bb_bringup'), 'launch', 'mock_robot.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'home': HOME, 'control': 'auto', 'nav': 'true'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


def int_parameter(name, value):
    return Parameter(name=name, value=ParameterValue(
        type=ParameterType.PARAMETER_INTEGER, integer_value=value))


def double_parameter(name, value):
    return Parameter(name=name, value=ParameterValue(
        type=ParameterType.PARAMETER_DOUBLE, double_value=value))


class TestNavigation(unittest.TestCase):

    nav_up = False
    nav_failed = False

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_navigation')
        cls.home = Home.load(HOME)
        cls.pose = None
        cls.node.create_subscription(PoseStamped, '/sim/pose', cls._on_pose, 10)
        cls.client = ActionClient(cls.node, GoToPlace, '/act/go_to_place')
        cls.bridge = cls.node.create_client(SetParameters, '/mock_safety_bridge/set_parameters')
        cls.skill = cls.node.create_client(SetParameters, '/go_to_place/set_parameters')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_pose(cls, msg):
        cls.pose = (msg.pose.position.x, msg.pose.position.y)

    def setUp(self):
        if TestNavigation.nav_up:
            return
        self.assertFalse(TestNavigation.nav_failed, 'Nav2 did not come up')
        TestNavigation.nav_failed = True  # Until shown otherwise, so later tests fail fast.
        self.assertTrue(self.client.wait_for_server(timeout_sec=START_TIMEOUT))
        end = time.monotonic() + START_TIMEOUT
        while True:  # GoToPlace answers UNSUPPORTED until Nav2 is up.
            result, _ = self.go('nowhere', timeout=20.0)
            if result.code != SkillCode.UNSUPPORTED or time.monotonic() > end:
                break
            self.spin_for(2.0)
        self.assertEqual(result.code, SkillCode.NOT_FOUND, result.detail)
        self.spin_for(5.0)  # Let the costmaps fill.
        TestNavigation.nav_up = True
        TestNavigation.nav_failed = False

    # Helpers

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def send(self, place, phases=None):
        def on_feedback(msg):
            if phases is not None:
                phases.append((time.monotonic(), msg.feedback.phase, self.pose))
        future = self.client.send_goal_async(
            GoToPlace.Goal(place=place), feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        handle = future.result()
        self.assertTrue(handle is not None and handle.accepted)
        return handle

    def wait_result(self, handle, timeout):
        future = handle.get_result_async()
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertTrue(future.done(), 'GoToPlace did not finish in time')
        return future.result().result, future.result().status

    def go(self, place, timeout=180.0, phases=None):
        return self.wait_result(self.send(place, phases), timeout)

    def set_params(self, client, *params):
        self.assertTrue(client.wait_for_service(timeout_sec=10.0))
        future = client.call_async(SetParameters.Request(parameters=list(params)))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(all(r.successful for r in future.result().results))

    def set_safety_state(self, state):
        self.set_params(self.bridge, int_parameter('state', state))

    def distance_to(self, place):
        x, y, _ = self.home.places[place]
        return math.hypot(self.pose[0] - x, self.pose[1] - y)

    # Tests

    def test_a_unknown_place_is_not_found(self):
        result, status = self.go('the_moon', timeout=20.0)
        self.assertEqual(result.code, SkillCode.NOT_FOUND)
        self.assertIn('mid_floor', result.detail)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)

    def test_b_place_in_a_keepout_zone_is_unreachable(self):
        result, _ = self.go('stair_landing', timeout=60.0)
        self.assertEqual(result.code, SkillCode.UNREACHABLE, result.detail)
        self.assertGreater(self.distance_to('stair_landing'), 0.8)

    def test_c_drives_to_a_place(self):
        phases = []
        result, status = self.go('mid_floor', phases=phases)
        self.assertEqual(result.code, SkillCode.SUCCESS, result.detail)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        self.spin_for(0.5)
        self.assertLess(self.distance_to('mid_floor'), 0.25)
        self.assertIn('drive', {phase for _, phase, _ in phases})

    def test_d_holds_while_motion_enable_is_down_then_carries_on(self):
        phases = []
        handle = self.send('start', phases)
        self.spin_for(4.0)
        self.set_safety_state(SafetyState.STATE_PAUSE)
        try:
            self.spin_for(1.0)
            held_at = self.pose
            self.spin_for(3.0)
            moved = math.hypot(self.pose[0] - held_at[0], self.pose[1] - held_at[1])
            self.assertLess(moved, 0.02, 'the base moved while paused')
            self.assertEqual(phases[-1][1], 'paused')
        finally:
            self.set_safety_state(SafetyState.STATE_RUN)
        result, _ = self.wait_result(handle, 180.0)
        self.assertEqual(result.code, SkillCode.SUCCESS, result.detail)
        self.assertLess(self.distance_to('start'), 0.25)

    def test_e_returns_safety_stop_when_paused_too_long(self):
        self.set_params(self.skill, double_parameter('pause_limit', 2.0))
        try:
            handle = self.send('mid_floor')
            self.spin_for(1.0)
            self.set_safety_state(SafetyState.STATE_FREEZE)
            result, _ = self.wait_result(handle, 15.0)
            self.assertEqual(result.code, SkillCode.SAFETY_STOP, result.detail)
        finally:
            self.set_safety_state(SafetyState.STATE_RUN)
            self.set_params(self.skill, double_parameter('pause_limit', 30.0))

    def test_f_cancel_is_preempted(self):
        handle = self.send('open_floor')
        self.spin_for(3.0)
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=10.0)
        result, status = self.wait_result(handle, 20.0)
        self.assertEqual(result.code, SkillCode.PREEMPTED)
        self.assertEqual(status, GoalStatus.STATUS_CANCELED)
