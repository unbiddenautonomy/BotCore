"""
A hand input adapter for a game controller: sensor_msgs/Joy becomes TeleopIntent.

It publishes /hmi/teleop at 50 Hz. The pinch is the deadman button: drive only
while it is held. Silence from the pad for 0.1 s reads as an open hand.
"""
import time

from bb_interfaces.msg import TeleopIntent
from bb_teleop.mapping import joy_to_intent, JoyConfig
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Joy


class JoyAdapter(Node):

    def __init__(self):
        super().__init__('joy_adapter')
        self._config = JoyConfig(
            deadman_button=self.declare_parameter('deadman_button', 4).value,
            forward_axis=self.declare_parameter('forward_axis', 1).value,
            turn_axis=self.declare_parameter('turn_axis', 3).value,
            joy_timeout=self.declare_parameter('joy_timeout', 0.1).value)
        rate = self.declare_parameter('rate', 50.0).value
        self._joy = None
        self._joy_time = None
        self._pub = self.create_publisher(TeleopIntent, '/hmi/teleop', 10)
        self.create_subscription(Joy, '/joy', self._on_joy, 10)
        self.create_timer(1.0 / rate, self._tick)

    def _on_joy(self, msg):
        self._joy = msg
        self._joy_time = time.monotonic()

    def _tick(self):
        buttons, axes, age = [], [], None
        if self._joy is not None:
            buttons, axes = self._joy.buttons, self._joy.axes
            age = time.monotonic() - self._joy_time
        gesture, intent_axes, hold = joy_to_intent(buttons, axes, age, self._config)
        msg = TeleopIntent()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.gesture = gesture
        msg.axes = [float(v) for v in intent_axes]
        msg.hold = hold
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = JoyAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
