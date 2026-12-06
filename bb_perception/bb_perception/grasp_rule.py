"""
The grasp planner's narrowest-side rule, with no ROS and no camera.

An object is a box or an upright cylinder resting on a surface, in a world frame with z up.
The rule returns ranked grasps for a two-jaw gripper on a five-joint arm. Such an arm can
point its gripper only in the vertical plane through its shoulder, so a grasp comes either
straight down (jaws turned by the wrist roll to close across the narrowest side) or level,
along the bearing from the shoulder to the object (jaws closing across whatever width the
object shows from that side).

Some objects need a hint, because their shape alone is not enough:
    rim     a wide, low dish (a steel thali): pinch its raised rim at the near edge
    edge    soft cloth: pinch a fold at the near edge
    handle  a bucket or a bag: grip the handle at handle_height above the object's top
An object too flat to pinch off a hard surface (a phone lying flat) gets no grasp and the
reason, so the caller can slide it to an edge first or ask for help.
"""
import math

JAW_MAX = 0.09        # m. Jaw tips apart at about 1.1 rad on the model. PLACEHOLDER
JAW_MARGIN = 0.01     # m of opening kept beyond the object.
FINGER_DEPTH = 0.03   # m the fingers wrap down past an object's top.
MIN_PINCH_HEIGHT = 0.015  # m. Lower than this, the jaws would scrape the surface.
MIN_SIDE_HEIGHT = 0.04    # m. A level grasp needs this much height to close on.
LIP_WIDTH = 0.02      # m opening for a rim, a cloth fold or a handle.


def footprint_extents(obj):
    """Return the object's horizontal size along and across its yaw: (along, across)."""
    if obj['shape'] == 'cylinder':
        return obj['size'][0], obj['size'][0]
    return obj['size'][0], obj['size'][1]


def height(obj):
    return obj['size'][1] if obj['shape'] == 'cylinder' else obj['size'][2]


def width_seen(obj, bearing):
    """Width the object shows to a gripper coming level along a bearing (rad)."""
    if obj['shape'] == 'cylinder':
        return obj['size'][0]
    rel = bearing - obj.get('yaw', 0.0)
    along, across = footprint_extents(obj)
    return abs(along * math.sin(rel)) + abs(across * math.cos(rel))


def near_edge(obj, bearing, inset):
    """Return the point on the outline nearest the arm, moved inset back inside it."""
    x, y = obj['at']
    if obj['shape'] == 'cylinder':
        reach = obj['size'][0] / 2.0
    else:
        rel = bearing - obj.get('yaw', 0.0)
        along, across = footprint_extents(obj)
        cos_r, sin_r = abs(math.cos(rel)), abs(math.sin(rel))
        reach = min(along / 2.0 / cos_r if cos_r > 1e-6 else math.inf,
                    across / 2.0 / sin_r if sin_r > 1e-6 else math.inf)
    reach = max(0.0, reach - inset)
    return x - reach * math.cos(bearing), y - reach * math.sin(bearing)


def grasps(obj, bearing, jaw_max=JAW_MAX):
    """
    Return (candidates, reason) for an object seen along a bearing from the shoulder.

    obj: {'shape': 'box'|'cylinder', 'size': [l, w, h] or [d, h], 'yaw', 'at': [x, y],
          'z': bottom height, optional 'hint' and 'handle_height'}.
    Each candidate: {'kind', 'position': (x, y, z) of the tool point, 'axis': unit vector
    the gripper points along, 'jaw_yaw': direction the jaws close along (rad),
    'width': opening needed, 'score': 0..1}. Best first. reason is '' when any exist.
    """
    h, bottom = height(obj), obj['z']
    top = bottom + h
    x, y = obj['at']
    open_max = jaw_max - JAW_MARGIN
    hint = obj.get('hint')
    down = (0.0, 0.0, -1.0)
    level = (math.cos(bearing), math.sin(bearing), 0.0)
    across_bearing = bearing + math.pi / 2.0

    if hint == 'rim':
        ex, ey = near_edge(obj, bearing, 0.01)
        return [{'kind': 'rim', 'position': (ex, ey, top - 0.01), 'axis': down,
                 'jaw_yaw': bearing, 'width': LIP_WIDTH, 'score': 0.6}], ''
    if hint == 'edge':
        ex, ey = near_edge(obj, bearing, 0.03)
        return [{'kind': 'edge', 'position': (ex, ey, bottom + min(h / 2.0, 0.015)),
                 'axis': down, 'jaw_yaw': bearing, 'width': LIP_WIDTH, 'score': 0.5}], ''
    if hint == 'handle':
        lift = obj.get('handle_height', 0.05)
        return [{'kind': 'handle', 'position': (x, y, top + lift), 'axis': down,
                 'jaw_yaw': obj.get('yaw', 0.0), 'width': LIP_WIDTH, 'score': 0.6}], ''

    along, across = footprint_extents(obj)
    narrow = min(along, across)
    narrow_yaw = obj.get('yaw', 0.0) + (0.0 if along <= across else math.pi / 2.0)
    tall = h > 2.0 * narrow and h > 0.12
    out, reasons = [], []

    if h < MIN_PINCH_HEIGHT:
        reasons.append(f'too flat to pinch ({h * 100:.1f} cm): slide it to an edge first')
    elif narrow > open_max:
        reasons.append(f'narrowest side {narrow * 100:.0f} cm is wider than the jaws')
    else:
        z = top - min(FINGER_DEPTH, h / 2.0)
        score = 0.6 + 0.3 * (1.0 - narrow / jaw_max) - (0.3 if tall else 0.0)
        out.append({'kind': 'top', 'position': (x, y, z), 'axis': down,
                    'jaw_yaw': narrow_yaw, 'width': narrow + JAW_MARGIN, 'score': score})
        # Turned a quarter, the fingers land on the other two sides: a second choice
        # when a neighbour stands where the first pair of fingers would go.
        wide = max(along, across)
        if wide <= open_max:
            out.append({'kind': 'top', 'position': (x, y, z), 'axis': down,
                        'jaw_yaw': narrow_yaw + math.pi / 2.0, 'width': wide + JAW_MARGIN,
                        'score': score - 0.05 - 0.3 * (wide - narrow) / jaw_max})

    side = width_seen(obj, bearing)
    if h >= MIN_SIDE_HEIGHT and side <= open_max:
        z = bottom + min(max(0.4 * h, 0.02), h - 0.01)
        score = 0.5 + 0.3 * (1.0 - side / jaw_max) + (0.2 if tall else 0.0)
        out.append({'kind': 'side', 'position': (x, y, z), 'axis': level,
                    'jaw_yaw': across_bearing, 'width': side + JAW_MARGIN, 'score': score})
    elif h >= MIN_SIDE_HEIGHT:
        reasons.append(f"{side * 100:.0f} cm wide from the arm's side")

    out.sort(key=lambda grasp: -grasp['score'])
    return out, '' if out else '; '.join(reasons) or 'no grasp'
