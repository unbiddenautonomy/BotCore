"""
The motion arbiter: one base command out of teleop, skill and Nav2, gated by motion enable.

It publishes /act/cmd_vel/arbitrated at a fixed rate, and that output is zero
whenever motion enable is false or has been silent for 0.2 s. It replaces
twist_mux: twist_mux's lock does fail closed on silence, but a locked twist_mux
publishes nothing rather than zero, and its lock is true for stop where motion
enable is true for go.
"""
import time

from bb_skills.arbiter_logic import Arbiter
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool

SOURCES = (  # name, topic, default timeout in s. Highest priority first.
    ('teleop', '/act/cmd_vel/teleop', 0.1),
    ('skill', '/act/cmd_vel/skill', 0.25),
    ('nav', '/act/cmd_vel/nav', 0.5),
)


class MotionArbiter(Node):

    def __init__(self):
        super().__init__('motion_arbiter')
        rate = self.declare_parameter('rate', 50.0).value
        sources = [(name, self.declare_parameter(f'{name}_timeout', timeout).value)
                   for name, _topic, timeout in SOURCES]
        self._arbiter = Arbiter(
            sources, self.declare_parameter('motion_enable_timeout', 0.2).value)
        self._source = None
        self._pub = self.create_publisher(TwistStamped, '/act/cmd_vel/arbitrated', 10)
        for name, topic, _timeout in SOURCES:
            self.create_subscription(
                TwistStamped, topic,
                lambda msg, name=name: self._arbiter.on_command(name, msg.twist, time.monotonic()),
                10)
        self.create_subscription(Bool, '/safety/motion_enable', self._on_enable, 10)
        self.create_timer(1.0 / rate, self._tick)

    def _on_enable(self, msg):
        self._arbiter.on_enable(msg.data, time.monotonic())
        if not msg.data:
            self._tick()  # Pass a stop on at once.

    def _tick(self):
        source, twist = self._arbiter.choose(time.monotonic())
        if source != self._source:
            self.get_logger().info(f'source: {source or "none, sending zero"}')
            self._source = source
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        if twist is not None:
            msg.twist = twist
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = MotionArbiter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
