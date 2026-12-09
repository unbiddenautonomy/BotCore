"""
Simulate the lidar and the range-sensor grid in a home, from the robot's odometry.

This is the light simulator that runs in CI next to the mock robot. It treats
the mock robot's /odom as the true pose, ray-casts /scan at the lidar's height,
casts a 3D cone for each ranger (so a ranger sees a shape once its beam has
spread up or down to reach it), and publishes a fixed map to odom transform in
place of localisation.

For tests only, it also publishes the true pose on /sim/pose, and moves the
robot to any pose in the map sent on /sim/teleport.
"""
from array import array
import math

from bb_sim import raycast
from bb_sim.home import Home
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import yaml

LIDAR_MIN_RANGE = 0.05
LIDAR_MAX_RANGE = 12.0


def compose(base, offset_x, offset_y=0.0):
    """Return the map position of a point given in the frame of a pose (x, y, yaw)."""
    x, y, yaw = base
    return (x + offset_x * math.cos(yaw) - offset_y * math.sin(yaw),
            y + offset_x * math.sin(yaw) + offset_y * math.cos(yaw))


def true_motion(truth, before, after, scale_error, turn_error, slip):
    """
    Return the true pose after an odometry step from before to after (x, y, yaw in odom).

    The wheels over-read distance by scale_error and turn by turn_error, and slip adds
    (forward, sideways, yaw) noise per square-root metre of travel.
    """
    dx, dy = after[0] - before[0], after[1] - before[1]
    cos_b, sin_b = math.cos(before[2]), math.sin(before[2])
    forward, side = cos_b * dx + sin_b * dy, -sin_b * dx + cos_b * dy
    turn = math.remainder(after[2] - before[2], 2.0 * math.pi)
    travel = math.sqrt(math.hypot(dx, dy) + 0.2 * abs(turn))
    forward = forward / (1.0 + scale_error) + slip[0] * travel
    side = side + slip[1] * travel
    turn = turn / (1.0 + turn_error) + slip[2] * travel
    mid = truth[2] + turn / 2.0
    return (truth[0] + forward * math.cos(mid) - side * math.sin(mid),
            truth[1] + forward * math.sin(mid) + side * math.cos(mid),
            truth[2] + turn)


class HomeSim(Node):

    def __init__(self):
        super().__init__('home_sim')
        self._home = Home.load(self.declare_parameter('home', '').value)
        with open(self.declare_parameter('robot_yaml', '').value) as stream:
            robot = yaml.safe_load(stream)
        rate = self.declare_parameter('rate', 10.0).value
        points = self.declare_parameter('scan_points', 360).value
        publish_map_tf = self.declare_parameter('publish_map_tf', True).value
        # Real lidars are good to a centimetre or so. Noise-free ranges put every hit on a
        # wall in one row of cells, which slam_toolbox drops on the map's +x and +y edges.
        self._range_noise = float(self.declare_parameter('range_noise', 0.0).value)
        seed = int(self.declare_parameter('seed', 0).value)
        self._rng = np.random.default_rng(seed or None)
        # Wheel odometry error, off by default: the share by which the wheels over-read
        # distance and turn (the base's real motion is that much shorter or longer than its
        # odometry says), and random slip, as standard deviations per square-root metre of
        # travel. The true pose drifts away from the odometry, as on a real base.
        self._odom_scale = float(self.declare_parameter('odom_scale_error', 0.0).value)
        self._odom_turn = float(self.declare_parameter('odom_turn_error', 0.0).value)
        self._odom_slip = float(self.declare_parameter('odom_slip', 0.0).value)
        self._odom_slip_yaw = float(self.declare_parameter('odom_slip_yaw', 0.0).value)
        self._odom_error = any((self._odom_scale, self._odom_turn, self._odom_slip,
                                self._odom_slip_yaw))

        geometry = robot['geometry']
        self._lidar_x = geometry['lidar_x']
        self._lidar_segments = self._home.segments_at(geometry['lidar_height'])
        # A lidar whose view is partly blocked keeps the same angular step over a narrower arc.
        fov = math.radians(float(geometry.get('lidar_fov_deg', 360.0)))
        step = 2.0 * math.pi / points
        count = points if fov >= 2.0 * math.pi - 1e-6 else int(round(fov / step)) + 1
        self._scan_angles = -fov / 2.0 + np.arange(count) * step
        if count == points:
            self._scan_angles = -math.pi + np.arange(points) * step
        self._odom_pose = (0.0, 0.0, 0.0)
        self._origin = self._home.start_pose  # Pose of the odom frame in the map.
        self._prisms = self._home.prisms()

        self._scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self._rangers = []
        rangers = robot['rangers']
        self._ranger_cfg = rangers
        # rangers false leaves the range sensors to a real safety bridge.
        publish_rangers = self.declare_parameter('rangers', True).value
        if robot['capabilities']['has_upper_rangers'] and publish_rangers:
            for row in range(rangers['rows']):
                height = rangers['first_row_height'] + row * rangers['spacing']
                for col in range(rangers['columns']):
                    name = f'r{row}c{col}'
                    offset_y = ((rangers['columns'] - 1) / 2.0 - col) * rangers['spacing']
                    publisher = self.create_publisher(
                        Range, f'/sense/rangers/{name}', qos_profile_sensor_data)
                    self._rangers.append((name, offset_y, height, publisher))

        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(PoseStamped, '/sim/teleport', self._on_teleport, 10)
        self._pose_pub = self.create_publisher(PoseStamped, '/sim/pose', 10)
        self.create_timer(1.0 / rate, self._tick)

        self._tf = StaticTransformBroadcaster(self) if publish_map_tf else None
        self._send_map_tf()

    def _send_map_tf(self):
        if self._tf is not None:
            x, y, yaw = self._origin
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = 'map'
            transform.child_frame_id = 'odom'
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation.z = math.sin(yaw / 2.0)
            transform.transform.rotation.w = math.cos(yaw / 2.0)
            self._tf.sendTransform(transform)

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        before, self._odom_pose = self._odom_pose, (
            msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        if self._odom_error:
            self._drift(before, self._odom_pose)

    def _drift(self, before, after):
        """Move the odom frame in the map so that the true motion differs from odometry's."""
        slip = (self._rng.normal(0.0, self._odom_slip), self._rng.normal(0.0, self._odom_slip),
                self._rng.normal(0.0, self._odom_slip_yaw))
        true_x, true_y, true_yaw = true_motion(
            self._map_pose_from(before), before, after, self._odom_scale, self._odom_turn, slip)
        origin_yaw = true_yaw - after[2]
        self._origin = (
            true_x - (after[0] * math.cos(origin_yaw) - after[1] * math.sin(origin_yaw)),
            true_y - (after[0] * math.sin(origin_yaw) + after[1] * math.cos(origin_yaw)),
            origin_yaw)

    def _on_teleport(self, msg):
        """Move the odom frame in the map so that the robot stands at the pose sent."""
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        origin_yaw = yaw - self._odom_pose[2]
        ox, oy = self._odom_pose[0], self._odom_pose[1]
        self._origin = (
            msg.pose.position.x - (ox * math.cos(origin_yaw) - oy * math.sin(origin_yaw)),
            msg.pose.position.y - (ox * math.sin(origin_yaw) + oy * math.cos(origin_yaw)),
            origin_yaw)
        self._send_map_tf()
        self._tick()

    def _map_pose(self):
        return self._map_pose_from(self._odom_pose)

    def _map_pose_from(self, odom_pose):
        x, y = compose(self._origin, odom_pose[0], odom_pose[1])
        return (x, y, self._origin[2] + odom_pose[2])

    def _tick(self):
        pose = self._map_pose()
        stamp = self.get_clock().now().to_msg()

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'lidar_link'
        scan.angle_min = float(self._scan_angles[0])
        scan.angle_max = float(self._scan_angles[-1])
        scan.angle_increment = float(self._scan_angles[1] - self._scan_angles[0])
        scan.range_min = LIDAR_MIN_RANGE
        scan.range_max = LIDAR_MAX_RANGE
        ranges = raycast.cast(
            compose(pose, self._lidar_x), self._scan_angles + pose[2],
            self._lidar_segments, LIDAR_MAX_RANGE)
        if self._range_noise > 0.0:
            ranges = ranges + self._rng.normal(0.0, self._range_noise, ranges.shape)
        scan.ranges = array('f', ranges.tolist())
        self._scan_pub.publish(scan)

        truth = PoseStamped()
        truth.header.stamp = stamp
        truth.header.frame_id = 'map'
        truth.pose.position.x, truth.pose.position.y = pose[0], pose[1]
        truth.pose.orientation.z = math.sin(pose[2] / 2.0)
        truth.pose.orientation.w = math.cos(pose[2] / 2.0)
        self._pose_pub.publish(truth)

        cfg = self._ranger_cfg
        fov = math.radians(cfg['fov_deg'])
        for name, offset_y, height, publisher in self._rangers:
            msg = Range()
            msg.header.stamp = stamp
            msg.header.frame_id = f'ranger_{name}_link'
            msg.radiation_type = Range.INFRARED
            msg.field_of_view = fov
            msg.min_range = float(cfg['min_range'])
            msg.max_range = float(cfg['max_range'])
            msg.range = raycast.cone3d(
                compose(pose, cfg['x'], offset_y), height, pose[2], fov, self._prisms,
                cfg['max_range'])
            publisher.publish(msg)


def main():
    rclpy.init()
    node = HomeSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
