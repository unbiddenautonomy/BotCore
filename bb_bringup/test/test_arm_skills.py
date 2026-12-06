"""
Contract test of /act/set_height, /act/stow and /act/perform on the mock robot.

It checks every result code the two skills claim: SUCCESS for each preset and for
a height, NOT_FOUND for an unknown preset, UNREACHABLE past the travel, a pause
and resume when motion enable drops, PREEMPTED on cancel, and SAFETY_STOP after
30 s without motion enable. Stow must leave every arm frame inside the footprint
(bb_description/test/test_reach.py checks the full collision geometry).
Perform plays the wave and the dance to SUCCESS, ending stowed and, for the dance,
facing where it started, and returns NOT_FOUND for an unknown routine.
The lift runs at 0.1 m/s here so the test stays short; the body's real speed is
in robot.yaml.
"""
import math
import os
import sys
import time
import unittest

from action_msgs.msg import GoalStatus
from bb_interfaces.action import Perform, SetHeight, Stow
from bb_interfaces.msg import Mode, SkillCode
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(__file__))
from arm_skill_helpers import CODE_NAMES, mock_robot, robot_yaml, SkillClient  # noqa: E402

ROBOT_YAML, ROBOT = robot_yaml(limits={'lift_max_speed': 0.1})
ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
ARM_FRAMES = ['arm_base_link', 'shoulder_link', 'upper_arm_link', 'lower_arm_link',
              'wrist_link', 'gripper_link', 'moving_jaw_so101_v1_link', 'tcp',
              'wrist_camera_link']


@pytest.mark.launch_test
def generate_test_description():
    return mock_robot(ROBOT_YAML, control='auto')


class TestArmSkills(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.skills = SkillClient('test_arm_skills')
        cls.tf = Buffer()
        cls.tf_listener = TransformListener(cls.tf, cls.skills.node)
        cls.yaw = None
        cls.skills.node.create_subscription(Odometry, '/odom', cls._on_odom, 10)

    @classmethod
    def _on_odom(cls, msg):
        q = msg.pose.pose.orientation
        cls.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    @classmethod
    def tearDownClass(cls):
        cls.skills.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        self.skills.control(Mode.CONTROL_AUTO)
        self.assertTrue(self.skills.spin_for(10.0, lambda: self.skills.enabled is True),
                        'motion enable did not come on in auto mode')

    def lift(self):
        return self.skills.joints['lift_joint']

    def set_height(self, preset='', height_m=0.0, timeout=60.0):
        return self.skills.run(SetHeight, '/act/set_height',
                               SetHeight.Goal(preset=preset, height_m=height_m), timeout)

    def assertCode(self, result, code):
        self.assertEqual(result.code, code,
                         f'{CODE_NAMES[result.code]} ({result.detail}), '
                         f'expected {CODE_NAMES[code]}')
        self.assertNotEqual(result.detail, '')

    def test_1_every_preset_and_a_height(self):
        for preset, value in ROBOT['height_presets'].items():
            with self.subTest(preset=preset):
                status, result = self.set_height(preset)
                self.assertCode(result, SkillCode.SUCCESS)
                self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
                self.skills.spin_for(0.3)
                self.assertAlmostEqual(self.lift(), value, delta=0.006)
        base = ROBOT['geometry']['arm_base_min_height']
        status, result = self.set_height(height_m=base + 0.3)
        self.assertCode(result, SkillCode.SUCCESS)
        self.skills.spin_for(0.3)
        self.assertAlmostEqual(self.lift(), 0.3, delta=0.006)

    def test_2_refuses_what_it_cannot_do(self):
        status, result = self.set_height('attic')
        self.assertCode(result, SkillCode.NOT_FOUND)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        travel = ROBOT['geometry']['lift_travel']
        for height in (0.0, ROBOT['geometry']['arm_base_min_height'] + travel + 0.05):
            with self.subTest(height=height):
                _, result = self.set_height(height_m=height)
                self.assertCode(result, SkillCode.UNREACHABLE)

    def test_3_stow_folds_inside_the_footprint(self):
        status, result = self.skills.run(Stow, '/act/stow', Stow.Goal())
        self.assertCode(result, SkillCode.SUCCESS)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        self.skills.spin_for(0.5)
        for name, value in zip(ARM_JOINTS, ROBOT['arm_poses']['stow']):
            self.assertAlmostEqual(self.skills.joints[name], value, delta=0.03, msg=name)
        geo = ROBOT['geometry']
        for frame in ARM_FRAMES:
            with self.subTest(frame=frame):
                self.assertTrue(self.skills.spin_for(
                    5.0, lambda: self.tf.can_transform('base_link', frame, Time())))
                p = self.tf.lookup_transform('base_link', frame, Time()).transform.translation
                self.assertLess(abs(p.x), geo['footprint_length'] / 2)
                self.assertLess(abs(p.y), geo['footprint_width'] / 2)
                self.assertGreater(p.z, geo['deck_height'])

    def test_4_pauses_without_motion_enable_and_resumes(self):
        self.set_height('floor')
        handle = self.skills.send(SetHeight, '/act/set_height', SetHeight.Goal(preset='table'))
        self.skills.spin_for(1.0)
        self.skills.control(Mode.CONTROL_MANUAL)  # no pinch held: motion enable goes false
        self.assertTrue(self.skills.spin_for(
            3.0, lambda: any('paused' in p for p in handle.phases)), 'the skill did not pause')
        held = self.lift()
        self.skills.spin_for(1.0)
        self.assertAlmostEqual(self.lift(), held, delta=0.002, msg='the lift kept moving')
        self.assertGreater(held, 0.0)
        self.assertLess(held, ROBOT['height_presets']['table'])
        self.skills.control(Mode.CONTROL_AUTO)
        status, result = self.skills.result(handle, 30.0)
        self.assertCode(result, SkillCode.SUCCESS)
        self.assertAlmostEqual(self.lift(), ROBOT['height_presets']['table'], delta=0.006)

    def test_5_cancel_returns_preempted_and_holds(self):
        self.set_height('table')
        handle = self.skills.send(SetHeight, '/act/set_height', SetHeight.Goal(preset='floor'))
        self.skills.spin_for(1.0)
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self.skills.node, cancel, timeout_sec=5.0)
        status, result = self.skills.result(handle, 10.0)
        self.assertCode(result, SkillCode.PREEMPTED)
        self.assertEqual(status, GoalStatus.STATUS_CANCELED)
        held = self.lift()
        self.skills.spin_for(1.0)
        self.assertAlmostEqual(self.lift(), held, delta=0.002, msg='the lift kept moving')
        self.assertGreater(held, 0.0)

    def test_6_safety_stop_after_30_s_paused(self):
        self.set_height('floor')
        self.skills.control(Mode.CONTROL_MANUAL)
        self.assertTrue(self.skills.spin_for(2.0, lambda: self.skills.enabled is False))
        start = time.monotonic()
        status, result = self.skills.run(
            SetHeight, '/act/set_height', SetHeight.Goal(preset='table'), timeout=45.0)
        self.assertCode(result, SkillCode.SAFETY_STOP)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertGreater(time.monotonic() - start, 29.0)
        self.assertAlmostEqual(self.lift(), 0.0, delta=0.002)

    def assertStowed(self):
        self.skills.spin_for(0.5)
        for name, value in zip(ARM_JOINTS, ROBOT['arm_poses']['stow']):
            self.assertAlmostEqual(self.skills.joints[name], value, delta=0.03, msg=name)

    def test_7_perform_plays_routines_and_ends_stowed(self):
        status, result = self.skills.run(Perform, '/act/perform', Perform.Goal(routine='wave'),
                                         timeout=90.0)
        self.assertCode(result, SkillCode.SUCCESS)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        self.assertStowed()

        self.assertTrue(self.skills.spin_for(5.0, lambda: self.yaw is not None), 'no /odom')
        start = self.yaw
        turns = []
        handle = self.skills.send(Perform, '/act/perform', Perform.Goal(routine='dance'))
        finished = handle.get_result_async()
        while not finished.done():
            self.skills.spin_for(0.1)
            turns.append(math.atan2(math.sin(self.yaw - start), math.cos(self.yaw - start)))
            self.assertLess(len(turns), 1200, 'the dance did not finish in 120 s')
        status, result = finished.result().status, finished.result().result
        self.assertCode(result, SkillCode.SUCCESS)
        self.assertGreater(max(turns), 0.4, 'the dance did not turn left')
        self.assertLess(min(turns), -0.4, 'the dance did not turn right')
        self.skills.spin_for(1.0)
        end = math.atan2(math.sin(self.yaw - start), math.cos(self.yaw - start))
        self.assertLess(abs(end), 0.1, 'the dance did not end facing where it started')
        self.assertStowed()

        status, result = self.skills.run(Perform, '/act/perform',
                                         Perform.Goal(routine='moonwalk'))
        self.assertCode(result, SkillCode.NOT_FOUND)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
