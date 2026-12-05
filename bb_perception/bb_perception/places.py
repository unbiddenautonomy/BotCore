"""
Named places in world memory, read from a YAML file. No ROS.

The file has a `places:` map. Each entry is either [x, y, yaw] in the map frame,
or {pose: [x, y, yaw], height_preset: <name>}. A simulated home file works as-is.
"""
import math

import yaml


def parse_places(data):
    """Return {name: (x, y, yaw, height_preset)} from the loaded YAML."""
    places = {}
    for name, entry in (data or {}).get('places', {}).items():
        preset = ''
        if isinstance(entry, dict):
            preset = str(entry.get('height_preset', ''))
            entry = entry['pose']
        x, y, yaw = (float(v) for v in entry)
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError(f'place {name} has a pose that is not a number')
        places[str(name)] = (x, y, yaw, preset)
    return places


def load_places(path):
    if not path:
        return {}
    with open(path) as stream:
        return parse_places(yaml.safe_load(stream))
