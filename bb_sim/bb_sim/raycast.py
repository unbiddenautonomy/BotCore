"""Cast rays against the shapes of a home, on a plane or in 3D. Pure numpy, no ROS."""
import numpy as np


def cast(origin, angles, segments, max_range):
    """
    Return the distance along each ray to the nearest segment.

    origin: (x, y) of the sensor in the map frame.
    angles: (M,) ray directions in the map frame, in radians.
    segments: (N, 4) array of x1, y1, x2, y2.
    max_range: rays that hit nothing closer return inf.
    """
    angles = np.asarray(angles, dtype=float)
    ranges = np.full(angles.shape, np.inf)
    segments = np.asarray(segments, dtype=float).reshape(-1, 4)
    if segments.shape[0] == 0 or angles.size == 0:
        return ranges

    ox, oy = origin
    dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]   # (M, 1)
    ax, ay = segments[:, 0][None, :], segments[:, 1][None, :]   # (1, N)
    ex, ey = segments[:, 2][None, :] - ax, segments[:, 3][None, :] - ay

    # Solve origin + t * d == a + u * e for t (along the ray) and u (along the segment).
    denom = dx * ey - dy * ex
    parallel = np.abs(denom) < 1e-12
    safe = np.where(parallel, 1.0, denom)
    t = ((ax - ox) * ey - (ay - oy) * ex) / safe
    u = ((ax - ox) * dy - (ay - oy) * dx) / safe
    hit = ~parallel & (t >= 0.0) & (u >= 0.0) & (u <= 1.0) & (t <= max_range)
    return np.where(hit, t, np.inf).min(axis=1)


def cone(origin, heading, fov, segments, max_range, rays=9):
    """Return the nearest distance inside a cone, as a time-of-flight ranger reports it."""
    angles = heading + np.linspace(-fov / 2.0, fov / 2.0, rays)
    return float(cast(origin, angles, segments, max_range).min())


def cone3d(origin, height, heading, fov, prisms, max_range, rays=9, rows=5):
    """
    Return the nearest distance inside a round cone, as a time-of-flight ranger reports it.

    Unlike cone(), the beam spreads up and down as well as sideways, so a sensor
    sees a shape whose height band it does not share once the beam has spread
    far enough to reach it, such as a chair seat between two rows of sensors.
    Rays outside the round cone are left out, and the floor counts as a shape.

    origin: (x, y) of the sensor in the map frame, height: its height above the floor.
    heading: direction of the sensor axis in the map frame. fov: full cone angle.
    prisms: (segments, bands, boxes) from Home.prisms().
    Returns the distance along the ray, as a sensor reports it, or inf.
    """
    half = fov / 2.0
    grid_az, grid_el = np.meshgrid(
        np.linspace(-half, half, rays), np.linspace(-half, half, rows))
    keep = np.hypot(grid_az, grid_el) <= half + 1e-9
    azimuths = heading + grid_az[keep]
    elevations = grid_el[keep]
    return float(cast3d(origin, height, azimuths, elevations, prisms, max_range).min())


def cast3d(origin, height, azimuths, elevations, prisms, max_range):
    """Return the 3D distance along each ray to the nearest shape or the floor, or inf."""
    segments, bands, boxes = prisms
    azimuths = np.asarray(azimuths, dtype=float)
    elevations = np.asarray(elevations, dtype=float)
    slope = np.tan(elevations)
    cos_el = np.cos(elevations)
    # Horizontal reach that keeps the 3D distance within max_range.
    reach = max_range * cos_el
    best = np.full(azimuths.shape, np.inf)

    # Vertical faces: each segment, if the ray is inside its height band where it crosses.
    if len(segments):
        t = _crossings(origin, azimuths, segments)
        z = height + np.where(np.isfinite(t), t, 0.0) * slope[:, None]
        inside = (z >= bands[:, 0][None, :]) & (z <= bands[:, 1][None, :])
        t = np.where(inside & (t <= reach[:, None]), t, np.inf)
        best = np.minimum(best, t.min(axis=1))

    # Horizontal faces: the underside and the top of each box, and the floor.
    ox, oy = origin
    for plane_z, box_mask in _planes(height, boxes):
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (plane_z - height) / slope
        t = np.where(np.isfinite(t) & (t > 0.0) & (t <= reach), t, np.inf)
        if box_mask is not None:
            cx, cy, cos_yaw, sin_yaw, hx, hy = box_mask
            reach_t = np.where(np.isfinite(t), t, 0.0)
            px = ox + reach_t * np.cos(azimuths) - cx
            py = oy + reach_t * np.sin(azimuths) - cy
            local_x = px * cos_yaw + py * sin_yaw
            local_y = -px * sin_yaw + py * cos_yaw
            t = np.where((np.abs(local_x) <= hx) & (np.abs(local_y) <= hy), t, np.inf)
        best = np.minimum(best, t)

    return best / cos_el


def _crossings(origin, angles, segments):
    """Return (M, N) horizontal distances along each ray to each segment, inf if missed."""
    ox, oy = origin
    dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]
    ax, ay = segments[:, 0][None, :], segments[:, 1][None, :]
    ex, ey = segments[:, 2][None, :] - ax, segments[:, 3][None, :] - ay
    denom = dx * ey - dy * ex
    parallel = np.abs(denom) < 1e-12
    safe = np.where(parallel, 1.0, denom)
    t = ((ax - ox) * ey - (ay - oy) * ex) / safe
    u = ((ax - ox) * dy - (ay - oy) * dx) / safe
    hit = ~parallel & (t >= 0.0) & (u >= 0.0) & (u <= 1.0)
    return np.where(hit, t, np.inf)


def _planes(height, boxes):
    """Yield (z, footprint) for each horizontal face a sensor at this height can see."""
    yield 0.0, None
    for box in boxes:
        cx, cy, cos_yaw, sin_yaw, hx, hy, bottom, top = box
        footprint = (cx, cy, cos_yaw, sin_yaw, hx, hy)
        if height < bottom:
            yield bottom, footprint
        elif height > top:
            yield top, footprint
