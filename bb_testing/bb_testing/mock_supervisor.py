"""
A stand-in for the supervisor and the safety bridge, for the mock robot only.

It owns the control mode, serves SetControlMode, and publishes motion enable
at 20 Hz: true in autonomous mode, and in manual mode only while a fresh
TeleopIntent says the pinch is held. It also publishes a SafetyState of RUN in
place of the safety bridge. The real supervisor lives in bb_safety.
"""
from bb_interfaces.msg import Mode, SafetyState, SkillCode, TeleopIntent
from bb_interfaces.srv import SetControlMode
from bb_testing import contract
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


class MockSupervisor(Node):

    def __init__(self):
        super().__init__('mock_supervisor')
        start = self.declare_parameter('control', 'manual').value
        self._control = Mode.CONTROL_AUTO if start == 'auto' else Mode.CONTROL_MANUAL
        self._last_hold = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._mode_pub = self.create_publisher(Mode, contract.TOPIC_MODE, latched)
        self._enable_pub = self.create_publisher(Bool, contract.TOPIC_MOTION_ENABLE, 10)
        self._state_pub = self.create_publisher(
            SafetyState, contract.TOPIC_SAFETY_STATE, 10)
        self.create_subscription(TeleopIntent, contract.TOPIC_TELEOP, self._on_teleop, 10)
        self.create_service(SetControlMode, contract.SET_CONTROL_MODE, self._on_set_mode)
        self.create_timer(1.0 / contract.MOTION_ENABLE_RATE_HZ, self._tick)
        self._publish_mode()

    def _on_teleop(self, msg):
        self._last_hold = self.get_clock().now() if msg.hold else None

    def _on_set_mode(self, request, response):
        if request.control not in (Mode.CONTROL_MANUAL, Mode.CONTROL_AUTO):
            response.code = SkillCode.UNSUPPORTED
            response.detail = f'unknown control mode {request.control}'
            response.accepted = False
            return response
        self._control = request.control
        self._last_hold = None
        self._publish_mode()
        response.code = SkillCode.SUCCESS
        response.detail = f'set by {request.source}'
        response.accepted = True
        return response

    def _held(self):
        if self._last_hold is None:
            return False
        age = (self.get_clock().now() - self._last_hold).nanoseconds * 1e-9
        return age <= contract.TELEOP_TIMEOUT_S

    def _enabled(self):
        return self._control == Mode.CONTROL_AUTO or self._held()

    def _publish_mode(self):
        mode = Mode()
        mode.control = self._control
        mode.activity = Mode.ACTIVITY_IDLE
        self._mode_pub.publish(mode)

    def _tick(self):
        self._enable_pub.publish(Bool(data=self._enabled()))
        state = SafetyState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.state = SafetyState.STATE_RUN
        state.relays_closed = True
        state.hold_line = self._held()
        self._state_pub.publish(state)


def main():
    rclpy.init()
    node = MockSupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
