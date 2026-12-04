"""
Stand in for every action and service server that is not written yet.

Each stub answers at once with the code listed for it in contract.py, so a
caller can be built and tested before the real server exists. When a real
server lands, add its name to the `skip` parameter in the bring-up launch file.
"""
from bb_interfaces.msg import SkillCode
from bb_testing import contract
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class StubServers(Node):

    def __init__(self):
        super().__init__('stub_servers')
        skip = set(self.declare_parameter('skip', ['']).value)
        self._servers = []
        for entry in contract.ACTIONS:
            if entry.name in skip:
                continue
            self._servers.append(ActionServer(
                self, contract.action_type(entry), entry.name,
                self._make_execute(entry)))
        for entry in contract.SERVICES:
            if entry.name in skip:
                continue
            self._servers.append(self.create_service(
                contract.service_type(entry), entry.name, self._make_serve(entry)))
        self.get_logger().info(f'serving {len(self._servers)} stubs')

    def _fill(self, entry, result):
        result.code = getattr(SkillCode, entry.stub_code)
        result.detail = f'stub: {entry.name} is not written yet ({entry.package})'
        return result

    def _make_execute(self, entry):
        result_type = contract.action_type(entry).Result

        def execute(goal_handle):
            result = self._fill(entry, result_type())
            if result.code == SkillCode.SUCCESS:
                goal_handle.succeed()
            else:
                goal_handle.abort()
            return result
        return execute

    def _make_serve(self, entry):
        def serve(request, response):
            return self._fill(entry, response)
        return serve


def main():
    rclpy.init()
    node = StubServers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
