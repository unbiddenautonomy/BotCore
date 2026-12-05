"""
The place half of world memory: serves /perceive/get_place from a places file.

Places come from the `places_file` parameter (see places.py). An unknown or
empty name answers NOT_FOUND, with the known names in the detail.
"""
import math

from bb_interfaces.msg import SkillCode
from bb_interfaces.srv import GetPlace
from bb_perception.places import load_places
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class PlaceMemory(Node):

    def __init__(self):
        super().__init__('place_memory')
        path = self.declare_parameter('places_file', '').value
        self._frame = self.declare_parameter('frame', 'map').value
        self._places = load_places(path)
        self.create_service(GetPlace, '/perceive/get_place', self._on_get_place)
        self.get_logger().info(f'{len(self._places)} places from {path or "nowhere"}')

    def _on_get_place(self, request, response):
        place = self._places.get(request.name)
        if place is None:
            response.code = SkillCode.NOT_FOUND
            known = ', '.join(sorted(self._places)) or 'none'
            response.detail = f'no place called "{request.name}". Known places: {known}'
            return response
        x, y, yaw, preset = place
        response.code = SkillCode.SUCCESS
        response.detail = ''
        response.place.name = request.name
        response.place.pose.header.frame_id = self._frame
        response.place.pose.header.stamp = self.get_clock().now().to_msg()
        response.place.pose.pose.position.x = x
        response.place.pose.pose.position.y = y
        response.place.pose.pose.orientation.z = math.sin(yaw / 2.0)
        response.place.pose.pose.orientation.w = math.cos(yaw / 2.0)
        response.place.height_preset = preset
        return response


def main():
    rclpy.init()
    node = PlaceMemory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
