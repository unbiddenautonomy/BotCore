"""
The ROS side shared by the bench tools: the base command, odometry, scans and the mode.

Everything goes through the robot's own command chain, as a skill would: TwistStamped on
/act/cmd_vel/skill, then the arbiter, the collision monitor and the drive controller. So
the tools need auto mode, which they ask the supervisor for, and give back at the end.
The same code drives the simulated base and the real one.
"""
from dataclasses import dataclass
import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from bb_bench import scan_match
from bb_bench.odometry_calibration import relative
from bb_interfaces.msg import Mode, SafetyState
from bb_interfaces.srv import SetControlMode
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan, PointCloud2
import yaml

COMMAND_RATE = 20.0  # Hz
STILL_SPEED = 0.003  # m/s and (scaled by STILL_TURN) rad/s below which the base is still
STILL_TURN = 0.01


class BaseStuck(RuntimeError):
    pass


@dataclass
class Capture:
    points: np.ndarray   # lidar hits in the lidar frame, median of several scans
    odom: tuple          # odometry pose (x, y, yaw) at the time


def default_robot_yaml():
    return os.path.join(get_package_share_directory('bb_description'), 'config', 'robot.yaml')


def load_robot(path):
    with open(path or default_robot_yaml()) as stream:
        return yaml.safe_load(stream)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Bench:

    def __init__(self, node, robot):
        self.node = node
        self.robot = robot
        self.scan = None
        self.odom = None          # (x, y, yaw)
        self.speed = (0.0, 0.0)   # measured (linear, angular) from the wheels
        self.speed_log = []       # (time, linear, angular), while recording
        self.recording = False
        self.safety = None        # (time, state) of the last /safety/state
        self.safety_log = []      # (time, state) whenever the state changes
        self.mode = None
        self.range_memory = False
        self.sent_at = 0.0
        node.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        node.create_subscription(Odometry, '/odom', self._on_odom, 20)
        node.create_subscription(SafetyState, '/safety/state', self._on_safety, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Mode, '/plan/mode', self._on_mode, latched)
        node.create_subscription(PointCloud2, '/perceive/range_memory', self._on_memory, 1)
        self.cmd = node.create_publisher(TwistStamped, '/act/cmd_vel/skill', 10)
        self.set_mode = node.create_client(SetControlMode, '/plan/set_control_mode')

    # Inputs

    def _on_scan(self, msg):
        self.scan = msg

    def _on_odom(self, msg):
        pose = msg.pose.pose
        self.odom = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
        self.speed = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        if self.recording:
            self.speed_log.append((time.monotonic(), *self.speed))

    def _on_safety(self, msg):
        now = time.monotonic()
        if self.safety is None or self.safety[1] != msg.state:
            self.safety_log.append((now, msg.state))
        self.safety = (now, msg.state)

    def _on_mode(self, msg):
        self.mode = msg

    def _on_memory(self, _):
        self.range_memory = True

    # Waiting

    def spin_for(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(self.node, timeout_sec=0.01)
        return until()

    def wait_ready(self, timeout=180.0):
        """Wait for scans, odometry, the mode and, with range sensors, the range memory."""
        rangers = self.robot['capabilities']['has_upper_rangers']
        ready = self.spin_for(timeout, lambda: (
            self.scan is not None and self.odom is not None and self.mode is not None
            and (self.range_memory or not rangers)))
        if not ready:
            missing = [name for name, ok in (
                ('/scan', self.scan), ('/odom', self.odom), ('/plan/mode', self.mode),
                ('/perceive/range_memory', self.range_memory or not rangers)) if not ok]
            raise RuntimeError(f'nothing on {", ".join(missing)} after {timeout:.0f} s')

    # The mode

    def request_mode(self, control):
        if not self.set_mode.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('no /plan/set_control_mode: is the supervisor running?')
        future = self.set_mode.call_async(SetControlMode.Request(control=control, source='bench'))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        if not future.done() or not future.result().accepted:
            raise RuntimeError(f'the supervisor refused control mode {control}')
        self.spin_for(1.0, lambda: self.mode.control == control)

    def take_auto(self):
        """Switch to auto mode. Return the mode to give back."""
        before = self.mode.control
        if before != Mode.CONTROL_AUTO:
            self.request_mode(Mode.CONTROL_AUTO)
        return before

    # The base

    def send(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.cmd.publish(msg)
        self.sent_at = time.monotonic()

    def send_due(self):
        return time.monotonic() - self.sent_at >= 1.0 / COMMAND_RATE

    def still(self):
        return abs(self.speed[0]) < STILL_SPEED and abs(self.speed[1]) < STILL_TURN

    def settle(self, hold=0.5, timeout=5.0):
        """Send zero until the wheels have been still for hold seconds."""
        since, end = None, time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if self.send_due():
                self.send(0.0, 0.0)
            if not self.still():
                since = None
            elif since is None:
                since = time.monotonic()
            elif time.monotonic() - since >= hold:
                return True
        return False

    def capture(self, scans=10):
        """Settle, then return the median of several scans and the odometry pose."""
        self.settle()
        ranges, last = [], None
        while len(ranges) < scans:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.send_due():
                self.send(0.0, 0.0)
            if self.scan is not None and self.scan is not last:
                last = self.scan
                # Beams line up only between scans of one length.
                if not ranges or len(last.ranges) == len(ranges[0]):
                    ranges.append(np.asarray(last.ranges, dtype=float))
        scan = self.scan
        points = scan_match.to_points(
            scan_match.median_ranges(ranges), scan.angle_min, scan.angle_increment,
            scan.range_min, scan.range_max)
        return Capture(points, self.odom)

    def drive_straight(self, distance, speed=0.1, stuck_after=5.0):
        """Drive distance metres by odometry, holding the heading, and stop."""
        start, best, best_at = self.odom, abs(distance), time.monotonic()
        while True:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            moved = relative(start, self.odom)
            remaining = distance - moved[0]
            if abs(remaining) < 0.003:
                break
            if abs(remaining) < best - 0.005:
                best, best_at = abs(remaining), time.monotonic()
            if time.monotonic() - best_at > stuck_after:
                raise BaseStuck(f'the base stopped {abs(remaining):.2f} m short')
            if self.send_due():
                linear = math.copysign(min(speed, 0.6 * abs(remaining) + 0.02), remaining)
                self.send(linear, max(-0.2, min(0.2, -2.0 * moved[2])))
        self.settle()

    def turn(self, angle, speed=0.4, stuck_after=5.0):
        """Turn angle radians on the spot by odometry, and stop."""
        last, turned = self.odom[2], 0.0
        best, best_at = abs(angle), time.monotonic()
        while True:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            turned += math.remainder(self.odom[2] - last, 2.0 * math.pi)
            last = self.odom[2]
            remaining = angle - turned
            if abs(remaining) < 0.003:
                break
            if abs(remaining) < best - 0.01:
                best, best_at = abs(remaining), time.monotonic()
            if time.monotonic() - best_at > stuck_after:
                raise BaseStuck(f'the base stopped {math.degrees(abs(remaining)):.0f} deg short')
            if self.send_due():
                self.send(0.0, math.copysign(min(speed, 1.5 * abs(remaining) + 0.05), remaining))
        self.settle()

    def stop(self):
        for _ in range(5):
            self.send(0.0, 0.0)
            self.spin_for(0.05)
