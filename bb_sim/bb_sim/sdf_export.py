"""
Write a home description as a Gazebo world, so one home file serves both simulators.

Usage: ros2 run bb_sim sdf_export <home.yaml> <world.sdf>
"""
import math
import sys
import xml.etree.ElementTree as ET

from bb_sim.home import Home


def _box_model(world, name, x, y, z, yaw, size):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}'
    link = ET.SubElement(model, 'link', name='link')
    for tag in ('collision', 'visual'):
        geometry = ET.SubElement(ET.SubElement(link, tag, name=tag), 'geometry')
        ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = (
            f'{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}')


def to_sdf(home):
    """Return the home as an SDF world element."""
    sdf = ET.Element('sdf', version='1.9')
    world = ET.SubElement(sdf, 'world', name=home.name)
    ET.SubElement(ET.SubElement(world, 'include'), 'uri').text = (
        'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Ground Plane')
    ET.SubElement(ET.SubElement(world, 'include'), 'uri').text = (
        'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Sun')
    for index, (x1, y1, x2, y2) in enumerate(home.walls):
        length = math.hypot(x2 - x1, y2 - y1)
        _box_model(
            world, f'wall_{index}', (x1 + x2) / 2.0, (y1 + y2) / 2.0, home.wall_height / 2.0,
            math.atan2(y2 - y1, x2 - x1), (length, home.wall_thickness, home.wall_height))
    for box in home.boxes:
        bottom, top = box['z']
        _box_model(
            world, box['name'], box['centre'][0], box['centre'][1], (bottom + top) / 2.0,
            box.get('yaw', 0.0), (box['size'][0], box['size'][1], top - bottom))
    return sdf


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    tree = ET.ElementTree(to_sdf(Home.load(sys.argv[1])))
    ET.indent(tree)
    tree.write(sys.argv[2], xml_declaration=True, encoding='unicode')
