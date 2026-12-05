"""
The supervisor: the stop state, the control mode, motion enable and the heartbeat.

It reads the safety bridge's /safety/state and the hand's /hmi/teleop, serves
/plan/set_control_mode, and publishes the latched /plan/mode, /safety/motion_enable
at 20 Hz, and /safety/heartbeat on every tick that runs on time. If this node
dies, motion enable goes silent and every consumer reads that as false within 0.2 s.

Arm controllers are never switched here: they stay active, and a skill that
loses motion enable cancels its trajectory goal, which makes the controller hold.
"""
import time

from bb_interfaces.msg import Mode, SafetyState, SkillCode, TeleopIntent
from bb_interfaces.srv import SetControlMode
from bb_safety.supervisor_logic import SupervisorConfig, SupervisorLogic
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty


class Supervisor(Node):

    def __init__(self):
        super().__init__('supervisor')
        start = self.declare_parameter('control', 'manual').value
        config = SupervisorConfig(
            rate_hz=self.declare_parameter('rate', 20.0).value,
            teleop_timeout=self.declare_parameter('teleop_timeout', 0.1).value,
            safety_state_timeout=self.declare_parameter('safety_state_timeout', 0.25).value)
        self._logic = SupervisorLogic(
            config, Mode.CONTROL_AUTO if start == 'auto' else Mode.CONTROL_MANUAL)
        self._published_mode = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._mode_pub = self.create_publisher(Mode, '/plan/mode', latched)
        self._enable_pub = self.create_publisher(Bool, '/safety/motion_enable', 10)
        self._heartbeat_pub = self.create_publisher(Empty, '/safety/heartbeat', 10)
        self.create_subscription(SafetyState, '/safety/state', self._on_safety_state, 10)
        self.create_subscription(TeleopIntent, '/hmi/teleop', self._on_teleop, 10)
        self.create_service(SetControlMode, '/plan/set_control_mode', self._on_set_mode)
        self.create_timer(1.0 / config.rate_hz, self._tick)
        self._publish_mode(time.monotonic())

    def _on_safety_state(self, msg):
        self._logic.on_safety_state(msg.state, time.monotonic())

    def _on_teleop(self, msg):
        self._logic.on_teleop(msg.hold, time.monotonic())

    def _on_set_mode(self, request, response):
        accepted, detail = self._logic.set_control(request.control)
        response.accepted = accepted
        response.code = SkillCode.SUCCESS if accepted else SkillCode.UNSUPPORTED
        response.detail = f'{detail} (asked by {request.source})'
        if accepted:
            self.get_logger().info(f'control mode {request.control} set by {request.source}')
            self._publish_mode(time.monotonic(), force=True)
        return response

    def _publish_mode(self, now, force=False):
        mode = (self._logic.control, self._logic.activity(now))
        if force or mode != self._published_mode:
            self._published_mode = mode
            self._mode_pub.publish(Mode(control=mode[0], activity=mode[1]))

    def _tick(self):
        now = time.monotonic()
        on_time = self._logic.tick(now)
        self._enable_pub.publish(Bool(data=self._logic.motion_enable(now)))
        self._publish_mode(now)
        if on_time:
            self._heartbeat_pub.publish(Empty())
        else:
            self.get_logger().warn(
                'control loop ran late: heartbeat withheld', throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = Supervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
