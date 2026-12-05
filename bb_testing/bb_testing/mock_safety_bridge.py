"""
A stand-in for the safety bridge, for the mock robot only.

It publishes /safety/state at 20 Hz in place of the safety controller. The state
is the `state` parameter, RUN by default; a test can set it at run time, for
example `ros2 param set /mock_safety_bridge state 2` for a freeze. hold_line
mirrors the pinch on /hmi/teleop, as the hold wire would.
"""
from bb_interfaces.msg import SafetyState, TeleopIntent
from bb_testing import contract
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class MockSafetyBridge(Node):

    def __init__(self):
        super().__init__('mock_safety_bridge')
        self.declare_parameter('state', SafetyState.STATE_RUN)
        self.declare_parameter('causes', 0)
        self._last_hold = None
        self._pub = self.create_publisher(SafetyState, contract.TOPIC_SAFETY_STATE, 10)
        self.create_subscription(TeleopIntent, contract.TOPIC_TELEOP, self._on_teleop, 10)
        self.create_timer(1.0 / contract.MOTION_ENABLE_RATE_HZ, self._tick)

    def _on_teleop(self, msg):
        self._last_hold = self.get_clock().now() if msg.hold else None

    def _held(self):
        if self._last_hold is None:
            return False
        age = (self.get_clock().now() - self._last_hold).nanoseconds * 1e-9
        return age <= contract.TELEOP_TIMEOUT_S

    def _tick(self):
        msg = SafetyState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = self.get_parameter('state').value
        msg.causes = self.get_parameter('causes').value
        msg.relays_closed = msg.state == SafetyState.STATE_RUN
        msg.hold_line = self._held()
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = MockSafetyBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
