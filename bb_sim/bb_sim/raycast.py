"""Cast rays against wall segments on a plane. Pure numpy, no ROS."""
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
