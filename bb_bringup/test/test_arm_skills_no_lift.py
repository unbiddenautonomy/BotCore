"""On a body with no lift (lift: none), SetHeight returns UNSUPPORTED and Stow still works."""
import os
import sys
import unittest

from action_msgs.msg import GoalStatus
from bb_interfaces.action import SetHeight, Stow
from bb_interfaces.msg import SkillCode
import pytest
import rclpy

sys.path.insert(0, os.path.dirname(__file__))
from arm_skill_helpers import mock_robot, robot_yaml, SkillClient  # noqa: E402

ROBOT_YAML, ROBOT = robot_yaml(body={'lift': 'none'}, capabilities={'has_lift': False})


@pytest.mark.launch_test
def generate_test_description():
    return mock_robot(ROBOT_YAML, control='auto')


class TestNoLift(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.skills = SkillClient('test_arm_skills_no_lift')

    @classmethod
    def tearDownClass(cls):
        cls.skills.node.destroy_node()
        rclpy.shutdown()

    def test_set_height_is_unsupported(self):
        for goal in (SetHeight.Goal(preset='table'), SetHeight.Goal(height_m=0.5)):
            with self.subTest(goal=goal):
                status, result = self.skills.run(SetHeight, '/act/set_height', goal)
                self.assertEqual(result.code, SkillCode.UNSUPPORTED, result.detail)
                self.assertEqual(status, GoalStatus.STATUS_ABORTED)

    def test_stow_still_works(self):
        self.assertTrue(self.skills.spin_for(20.0, lambda: self.skills.enabled is True))
        _, result = self.skills.run(Stow, '/act/stow', Stow.Goal())
        self.assertEqual(result.code, SkillCode.SUCCESS, result.detail)
