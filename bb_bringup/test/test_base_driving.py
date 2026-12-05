"""
Base driving and obstacle safety on the mock robot, through the whole command chain.

A person drives with the hand (TeleopIntent on /hmi/teleop) in manual mode, so
every command goes teleop mapper -> arbiter -> collision monitor -> drive. The
mock robot runs in the obstacle course home, and the light simulator moves it
to the start of each approach.

Checks:
- only the collision monitor publishes /act/cmd_vel/safe, and only the arbiter
  publishes /act/cmd_vel/arbitrated;
- an open hand, or silence from the hand, brings the base to rest within 0.5 s;
- driving straight at a wall, a chair leg, a table edge, an open drawer and a
  chair seat, head-on and at 30 degrees to either side, the base stops without
  touching it.
"""
import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from bb_interfaces.msg import Mode, TeleopIntent
from bb_interfaces.srv import SetControlMode
from bb_sim.home import footprint, Home
from geometry_msgs.msg import PoseStamped, TwistStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import JointState, PointCloud2
import yaml

HOME = os.path.join(get_package_share_directory('bb_sim'), 'homes', 'obstacle_course.yaml')
START_TIMEOUT = 90.0
STANDOFF = 0.6        # m of clear floor between the robot and the obstacle at the start.
DRIVE_TIME = 7.0      # s of full stick toward the obstacle.
OPEN_HAND_LIMIT = 0.5  # s from an open hand to the base at rest.


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('bb_bringup'), 'launch', 'mock_robot.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'home': HOME, 'control': 'manual'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestBaseDriving(unittest.TestCase):

    chain_up = False

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_base_driving')
        with open(os.path.join(
                get_package_share_directory('bb_description'), 'config', 'robot.yaml')) as f:
            cls.robot = yaml.safe_load(f)
        cls.home = Home.load(HOME)
        cls.length = cls.robot['geometry']['footprint_length']
        cls.width = cls.robot['geometry']['footprint_width']
        cls.pose = None
        cls.wheel_speed = None
        cls.odom_seen = False
        cls.memory_seen = False
        cls.node.create_subscription(
            Odometry, '/odom', lambda _msg: setattr(cls, 'odom_seen', True), 10)
        cls.node.create_subscription(
            PointCloud2, '/perceive/range_memory',
            lambda _msg: setattr(cls, 'memory_seen', True), 10)
        cls.node.create_subscription(PoseStamped, '/sim/pose', cls._on_pose, 10)
        cls.node.create_subscription(JointState, '/joint_states', cls._on_joints, 10)
        cls.teleop_pub = cls.node.create_publisher(TeleopIntent, '/hmi/teleop', 10)
        cls.teleport_pub = cls.node.create_publisher(PoseStamped, '/sim/teleport', 10)
        cls.skill_pub = cls.node.create_publisher(TwistStamped, '/act/cmd_vel/skill', 10)
        cls.set_mode = cls.node.create_client(SetControlMode, '/plan/set_control_mode')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_pose(cls, msg):
        q = msg.pose.orientation
        cls.pose = (msg.pose.position.x, msg.pose.position.y, 2.0 * math.atan2(q.z, q.w))

    @classmethod
    def _on_joints(cls, msg):
        speeds = [abs(v) for name, v in zip(msg.name, msg.velocity) if 'wheel' in name]
        if speeds:
            cls.wheel_speed = max(speeds)

    def setUp(self):
        self.wait_for_chain()

    # Helpers

    def spin_for(self, seconds, each=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if each is not None:
                each()
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait_for_chain(self):
        """Wait until the sim, the drive controller and the collision monitor are all up."""
        if TestBaseDriving.chain_up:
            return
        end = time.monotonic() + START_TIMEOUT
        while (self.pose is None or self.wheel_speed is None or not self.odom_seen
               or not self.memory_seen
               or self.node.count_publishers('/act/cmd_vel/safe') == 0):
            self.assertLess(time.monotonic(), end, 'the mock robot did not come up')
            rclpy.spin_once(self.node, timeout_sec=0.1)
        # The drive controller's odom transform must reach the collision monitor too.
        self.spin_for(3.0)
        TestBaseDriving.chain_up = True

    def send_intent(self, hold, forward=0.0):
        intent = TeleopIntent()
        intent.header.stamp = self.node.get_clock().now().to_msg()
        intent.gesture = TeleopIntent.GESTURE_DRIVE
        intent.axes = [float(forward), 0.0, 0.0]
        intent.hold = hold
        self.teleop_pub.publish(intent)

    def drive(self, forward, seconds, on_pose=None):
        """Hold the pinch with the stick at forward, sending at 50 Hz, for some seconds."""
        next_send = [time.monotonic()]

        def each():
            if time.monotonic() >= next_send[0]:
                self.send_intent(True, forward)
                next_send[0] += 0.02
            if on_pose is not None and self.pose is not None:
                on_pose(self.pose)
        self.spin_for(seconds, each)

    def set_control(self, control):
        self.assertTrue(self.set_mode.wait_for_service(timeout_sec=10.0))
        future = self.set_mode.call_async(SetControlMode.Request(control=control, source='test'))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.result().accepted)

    def back_away(self, distance):
        """Reverse as a skill would, in auto mode: a hand may only reverse slowly."""
        self.set_control(Mode.CONTROL_AUTO)
        next_send = [time.monotonic()]

        def each():
            if time.monotonic() >= next_send[0]:
                cmd = TwistStamped()
                cmd.header.stamp = self.node.get_clock().now().to_msg()
                cmd.header.frame_id = 'base_link'
                cmd.twist.linear.x = -0.15
                self.skill_pub.publish(cmd)
                next_send[0] += 0.02
        self.spin_for(distance / 0.15, each)
        self.spin_for(0.3)
        self.set_control(Mode.CONTROL_MANUAL)

    def teleport(self, pose):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y = pose[0], pose[1]
        msg.pose.orientation.z = math.sin(pose[2] / 2.0)
        msg.pose.orientation.w = math.cos(pose[2] / 2.0)
        self.teleport_pub.publish(msg)
        self.spin_for(0.2)
        self.assertTrue(math.hypot(self.pose[0] - pose[0], self.pose[1] - pose[1]) < 0.02,
                        f'teleport to {pose} failed, at {self.pose}')

    def clearance(self, pose):
        return self.home.clearance(footprint(pose, self.length, self.width))

    def time_to_rest(self, release):
        """Drive on open floor, call release() each tick, and return seconds until at rest."""
        self.teleport(self.home.places['open_floor'])
        self.spin_for(0.6)
        self.drive(1.0, 1.0)
        self.assertGreater(self.wheel_speed, 1.0, 'the base never got moving')
        start = time.monotonic()
        while time.monotonic() - start < 2.0:
            release()
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if self.wheel_speed < 1e-3:
                return time.monotonic() - start
        return math.inf

    # Tests

    def test_a_each_link_of_the_chain_has_one_publisher(self):
        self.spin_for(1.0)
        for topic, node in (('/act/cmd_vel/safe', 'collision_monitor'),
                            ('/act/cmd_vel/arbitrated', 'motion_arbiter')):
            publishers = [info.node_name for info in
                          self.node.get_publishers_info_by_topic(topic)]
            self.assertEqual(publishers, [node], topic)

    def test_b_open_hand_brings_the_base_to_rest_within_half_a_second(self):
        rest = self.time_to_rest(lambda: self.send_intent(False))
        self.assertLessEqual(rest, OPEN_HAND_LIMIT)

    def test_c_silent_hand_brings_the_base_to_rest_within_half_a_second(self):
        rest = self.time_to_rest(lambda: None)
        self.assertLessEqual(rest, OPEN_HAND_LIMIT)

    def test_d_stops_short_of_every_obstacle(self):
        results = []
        for name, (x, y, heading) in sorted(self.home.approaches.items()):
            for degrees in (0, 30, -30):
                with self.subTest(obstacle=name, angle=degrees):
                    results.append(self.approach(name, x, y, heading + math.radians(degrees)))
        for line in results:
            print(line)

    def approach(self, name, x, y, heading):
        # Back away from the last obstacle past the sensors' blind range (0.41 m), so
        # that at the new place they see through what the range memory holds from it.
        self.back_away(0.45)
        start = self.home.standoff((x, y), heading, self.length, self.width, STANDOFF)
        self.teleport(start)
        self.spin_for(0.6)  # Let every sensor and the range memory see the new place.

        closest = [math.inf, '']

        def watch(pose):
            gap, nearest = self.clearance(pose)
            if gap < closest[0]:
                closest[:] = [gap, nearest]
        self.drive(1.0, DRIVE_TIME, on_pose=watch)
        self.spin_for(0.3)

        travelled = math.hypot(self.pose[0] - start[0], self.pose[1] - start[1])
        final_gap, final_nearest = self.clearance(self.pose)
        line = (f'{name} at {math.degrees(heading):.0f} deg: travelled {travelled:.2f} m, '
                f'closest {closest[0]:.3f} m to {closest[1]}, '
                f'stopped {final_gap:.3f} m from {final_nearest}')
        self.assertGreater(closest[0], 0.0, 'touched: ' + line)
        self.assertGreater(travelled, 0.3, 'never drove up to it: ' + line)
        self.assertLess(final_gap, 0.25, 'stopped too early: ' + line)
        return line
