"""
Simulate the lidar and the range-sensor grid in a home, from the robot's odometry.

This is the light simulator that runs in CI next to the mock robot. It treats
the mock robot's /odom as the true pose, ray-casts /scan at the lidar's height
and one sensor_msgs/Range per ranger at its own height, and publishes a fixed
map to odom transform in place of localisation.
"""
from array import array
import math

from bb_sim import raycast
from bb_sim.home import Home
from geometry_msgs.msg import TransformStamped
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


class HomeSim(Node):

    def __init__(self):
        super().__init__('home_sim')
        self._home = Home.load(self.declare_parameter('home', '').value)
        with open(self.declare_parameter('robot_yaml', '').value) as stream:
            robot = yaml.safe_load(stream)
        rate = self.declare_parameter('rate', 10.0).value
        points = self.declare_parameter('scan_points', 360).value
        publish_map_tf = self.declare_parameter('publish_map_tf', True).value

        geometry = robot['geometry']
        self._lidar_x = geometry['lidar_x']
        self._lidar_segments = self._home.segments_at(geometry['lidar_height'])
        self._scan_angles = -math.pi + np.arange(points) * (2.0 * math.pi / points)
        self._odom_pose = (0.0, 0.0, 0.0)

        self._scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self._rangers = []
        rangers = robot['rangers']
        self._ranger_cfg = rangers
        if robot['capabilities']['has_upper_rangers']:
            for row in range(rangers['rows']):
                height = rangers['first_row_height'] + row * rangers['spacing']
                segments = self._home.segments_at(height)
                for col in range(rangers['columns']):
                    name = f'r{row}c{col}'
                    offset_y = ((rangers['columns'] - 1) / 2.0 - col) * rangers['spacing']
                    publisher = self.create_publisher(
                        Range, f'/sense/rangers/{name}', qos_profile_sensor_data)
                    self._rangers.append((name, offset_y, segments, publisher))

        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_timer(1.0 / rate, self._tick)

        if publish_map_tf:
            self._tf = StaticTransformBroadcaster(self)
            x, y, yaw = self._home.start_pose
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
        self._odom_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _map_pose(self):
        x, y = compose(self._home.start_pose, self._odom_pose[0], self._odom_pose[1])
        return (x, y, self._home.start_pose[2] + self._odom_pose[2])

    def _tick(self):
        pose = self._map_pose()
        stamp = self.get_clock().now().to_msg()

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'lidar_link'
        scan.angle_min = float(self._scan_angles[0])
        scan.angle_max = float(self._scan_angles[-1])
        scan.angle_increment = 2.0 * math.pi / len(self._scan_angles)
        scan.range_min = LIDAR_MIN_RANGE
        scan.range_max = LIDAR_MAX_RANGE
        ranges = raycast.cast(
            compose(pose, self._lidar_x), self._scan_angles + pose[2],
            self._lidar_segments, LIDAR_MAX_RANGE)
        scan.ranges = array('f', ranges.tolist())
        self._scan_pub.publish(scan)

        cfg = self._ranger_cfg
        fov = math.radians(cfg['fov_deg'])
        for name, offset_y, segments, publisher in self._rangers:
            msg = Range()
            msg.header.stamp = stamp
            msg.header.frame_id = f'ranger_{name}_link'
            msg.radiation_type = Range.INFRARED
            msg.field_of_view = fov
            msg.min_range = float(cfg['min_range'])
            msg.max_range = float(cfg['max_range'])
            msg.range = raycast.cone(
                compose(pose, cfg['x'], offset_y), pose[2], fov, segments, cfg['max_range'])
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
