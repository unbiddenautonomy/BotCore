"""
The teleop mapper: the hand's intent on /hmi/teleop becomes base velocity.

It publishes /act/cmd_vel/teleop at 50 Hz while a person drives in manual mode,
then a short tail of zeros when the hand opens, then nothing. The motion arbiter
gives these commands first priority. Arm jogging, skill goals and mode requests
from the hand are added here when the arm and the HMI land.
"""
import time

from bb_interfaces.msg import Mode, SafetyState, TeleopIntent
from bb_teleop.mapping import MapperConfig, TeleopMapper
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


class TeleopMapperNode(Node):

    def __init__(self):
        super().__init__('teleop_mapper')
        self._mapper = TeleopMapper(MapperConfig(
            max_speed=self.declare_parameter('max_speed', 0.15).value,
            max_turn=self.declare_parameter('max_turn', 0.6).value,
            max_reverse=self.declare_parameter('max_reverse', 0.05).value,
            teleop_timeout=self.declare_parameter('teleop_timeout', 0.1).value,
            deadband=self.declare_parameter('deadband', 0.05).value,
            zero_tail=self.declare_parameter('zero_tail', 0.3).value))
        rate = self.declare_parameter('rate', 50.0).value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(TwistStamped, '/act/cmd_vel/teleop', 10)
        self.create_subscription(TeleopIntent, '/hmi/teleop', self._on_intent, 10)
        self.create_subscription(Mode, '/plan/mode', self._on_mode, latched)
        self.create_subscription(SafetyState, '/safety/state', self._on_safety, 10)
        self.create_timer(1.0 / rate, self._tick)

    def _on_intent(self, msg):
        self._mapper.on_intent(msg.gesture, msg.axes, msg.hold, time.monotonic())
        self._tick()  # Answer an open hand at once, not at the next tick.

    def _on_mode(self, msg):
        self._mapper.on_mode(msg.control)

    def _on_safety(self, msg):
        self._mapper.on_safety_state(msg.state)

    def _tick(self):
        command = self._mapper.command(time.monotonic())
        if command is None:
            return
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = command
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = TeleopMapperNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
