"""
The motion arbiter alone: priority, and a zero output when motion enable drops or goes silent.
"""
import time
import unittest

from geometry_msgs.msg import TwistStamped
from launch import LaunchDescription
import launch_testing
import launch_testing.actions
from launch_ros.actions import Node
import pytest
import rclpy
from std_msgs.msg import Bool


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        Node(package='bb_skills', executable='motion_arbiter', name='motion_arbiter'),
        launch_testing.actions.ReadyToTest(),
    ])


class TestMotionArbiter(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_motion_arbiter')
        cls.out = []
        cls.node.create_subscription(
            TwistStamped, '/act/cmd_vel/arbitrated',
            lambda msg: cls.out.append((time.monotonic(), msg.twist.linear.x)), 10)
        cls.enable_pub = cls.node.create_publisher(Bool, '/safety/motion_enable', 10)
        cls.pubs = {name: cls.node.create_publisher(TwistStamped, f'/act/cmd_vel/{name}', 10)
                    for name in ('teleop', 'skill', 'nav')}

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        end = time.monotonic() + 30.0
        while self.node.count_publishers('/act/cmd_vel/arbitrated') == 0:
            self.assertLess(time.monotonic(), end, 'the arbiter did not start')
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def run_for(self, seconds, enable=None, commands=None):
        """Spin, sending enable at 20 Hz and commands at 50 Hz. Return the outputs seen."""
        start = time.monotonic()
        next_enable = start
        self.out.clear()
        while time.monotonic() - start < seconds:
            now = time.monotonic()
            if enable is not None and now >= next_enable:
                self.enable_pub.publish(Bool(data=enable))
                next_enable += 0.05
            for name, speed in (commands or {}).items():
                msg = TwistStamped()
                msg.header.stamp = self.node.get_clock().now().to_msg()
                msg.twist.linear.x = speed
                self.pubs[name].publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.02)
        return list(self.out)

    def test_enable_silence_zeroes_the_output_within_0_2_s(self):
        seen = self.run_for(1.0, enable=True, commands={'skill': 0.1})
        self.assertTrue(seen and seen[-1][1] == 0.1, 'enabled output should pass the command')
        last_enable = time.monotonic()
        seen = self.run_for(0.6, commands={'skill': 0.1})
        nonzero = [t - last_enable for t, speed in seen if speed != 0.0]
        self.assertTrue(seen)
        self.assertLessEqual(max(nonzero, default=0.0), 0.25)
        self.assertEqual(seen[-1][1], 0.0)

    def test_enable_false_zeroes_the_output_at_once(self):
        self.run_for(0.5, enable=True, commands={'skill': 0.1})
        seen = self.run_for(0.5, enable=False, commands={'skill': 0.1})
        self.assertTrue(seen)
        self.assertTrue(all(speed == 0.0 for _, speed in seen[2:]))

    def test_teleop_beats_skill_beats_nav(self):
        seen = self.run_for(0.6, enable=True, commands={'nav': 0.03, 'skill': 0.02})
        self.assertEqual(seen[-1][1], 0.02)
        seen = self.run_for(
            0.6, enable=True, commands={'nav': 0.03, 'skill': 0.02, 'teleop': 0.01})
        self.assertEqual(seen[-1][1], 0.01)
        seen = self.run_for(0.8, enable=True, commands={'nav': 0.03})
        self.assertEqual(seen[-1][1], 0.03)
