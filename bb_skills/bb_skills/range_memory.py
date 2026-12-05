"""
The range memory node: forward range sensors in, remembered obstacle points out.

It reads every /sense/rangers/r<row>c<col> and /odom, keeps what the sensors have
seen in the odom frame (see range_memory_logic), and publishes the points on
/perceive/range_memory as a PointCloud2 for the collision monitor. If any sensor
goes silent it stops publishing, and the collision monitor stops the base.
"""
import math
import time

from bb_skills.range_memory_logic import blind_range, RangeMemory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RangeMemoryNode(Node):

    def __init__(self):
        super().__init__('range_memory')
        rows = self.declare_parameter('rows', 6).value
        columns = self.declare_parameter('columns', 3).value
        spacing = self.declare_parameter('row_spacing', 0.18).value
        fov = math.radians(self.declare_parameter('fov_deg', 25.0).value)
        max_range = self.declare_parameter('max_range', 1.2).value
        self._min_range = self.declare_parameter('min_range', 0.03).value
        self._sensor_timeout = self.declare_parameter('sensor_timeout', 0.5).value
        self._base_frame = self.declare_parameter('base_frame', 'base_link').value
        self._memory = RangeMemory(
            fov, max_range, blind_range(spacing, fov),
            keep_radius=self.declare_parameter('keep_radius', 3.0).value,
            max_age=self.declare_parameter('max_age', 60.0).value)

        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._mounts = {}       # name -> (x, y, z, yaw) in the base frame
        self._latest = {}       # name -> (row, distance, arrival)
        self._fresh = set()     # names with a reading not yet added
        self._pose = None
        self._names = [f'r{row}c{col}' for row in range(rows) for col in range(columns)]
        for row in range(rows):
            for col in range(columns):
                name = f'r{row}c{col}'
                self.create_subscription(
                    Range, f'/sense/rangers/{name}',
                    lambda msg, name=name, row=row: self._on_range(name, row, msg),
                    qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self._pub = self.create_publisher(
            point_cloud2.PointCloud2, '/perceive/range_memory', 10)
        self.create_timer(1.0 / self.declare_parameter('rate', 10.0).value, self._tick)

    def _on_range(self, name, row, msg):
        distance = msg.range
        if not (self._min_range <= distance <= msg.max_range):
            distance = math.inf
        self._latest[name] = (row, distance, time.monotonic())
        self._fresh.add(name)

    def _on_odom(self, msg):
        p = msg.pose.pose
        self._pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _mount(self, name):
        if name not in self._mounts:
            t = self._tf.lookup_transform(
                self._base_frame, f'ranger_{name}_link', rclpy.time.Time())
            tr = t.transform
            self._mounts[name] = (
                tr.translation.x, tr.translation.y, tr.translation.z, yaw_of(tr.rotation))
        return self._mounts[name]

    def _tick(self):
        now = time.monotonic()
        silent = [n for n in self._names
                  if n not in self._latest or now - self._latest[n][2] > self._sensor_timeout]
        if silent or self._pose is None:
            self.get_logger().warn(
                f'waiting for {len(silent)} range sensors and odometry',
                throttle_duration_sec=2.0)
            return
        try:
            mounts = {name: self._mount(name) for name in self._fresh}
        except TransformException as error:
            self.get_logger().warn(f'no sensor transform yet: {error}', throttle_duration_sec=2.0)
            return
        x, y, yaw = self._pose
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        readings = []
        for name, (mx, my, mz, myaw) in mounts.items():
            row, distance, _ = self._latest[name]
            readings.append((x + mx * cos_yaw - my * sin_yaw, y + mx * sin_yaw + my * cos_yaw,
                             yaw + myaw, mz, row, distance))
        self._fresh.clear()
        self._memory.update(readings, (x, y), now)

        header = Header(frame_id='odom', stamp=self.get_clock().now().to_msg())
        points = [tuple(float(v) for v in p) for p in self._memory.obstacles()]
        self._pub.publish(point_cloud2.create_cloud_xyz32(header, points))


def main():
    rclpy.init()
    node = RangeMemoryNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
