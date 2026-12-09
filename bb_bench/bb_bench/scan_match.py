"""
Match two lidar scans of the same place: point-to-line ICP, in numpy, with no ROS.

match() returns the pose of the second scan's frame in the first's, which is how the
lidar moved between them. The odometry calibration compares that with the wheels.
"""
import math

import numpy as np

# Pairs further apart than these, in metres, are left out, coarse to fine.
PAIR_LIMITS = (0.5, 0.25, 0.1, 0.05)
STEPS_PER_LIMIT = 20
CONVERGED = 1e-5         # m and rad: an update this small ends a stage
MIN_PAIRS = 30


def to_points(ranges, angle_min, angle_increment, range_min, range_max):
    """Return the scan's hits as (N, 2) x, y in the lidar frame, in scan order."""
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + np.arange(ranges.size) * angle_increment
    ok = np.isfinite(ranges) & (ranges > range_min) & (ranges < range_max)
    return np.column_stack((ranges[ok] * np.cos(angles[ok]), ranges[ok] * np.sin(angles[ok])))


def median_ranges(scans):
    """Return the per-beam median of several scans of one length, ignoring missing beams."""
    stack = np.array([np.asarray(s, dtype=float) for s in scans])
    stack[~np.isfinite(stack)] = np.nan
    with np.errstate(all='ignore'):
        out = np.nanmedian(stack, axis=0)
    out[np.isnan(out)] = np.inf
    return out


def normals(points, half_window=2, max_gap=0.2, flatness=0.05):
    """
    Return a unit normal per point from its neighbours in scan order, NaN where none fits.

    A point gets no normal where the neighbours straddle a gap in the scan, or do not lie
    on a line (a corner, or clutter).
    """
    count = len(points)
    out = np.full((count, 2), np.nan)
    for i in range(half_window, count - half_window):
        near = points[i - half_window:i + half_window + 1]
        if np.max(np.hypot(*np.diff(near, axis=0).T)) > max_gap:
            continue
        centred = near - near.mean(axis=0)
        values, vectors = np.linalg.eigh(centred.T @ centred)
        if values[0] > flatness * values[1]:
            continue
        out[i] = vectors[:, 0]
    return out


def transform(points, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + np.array([x, y])


def match(reference, scan, guess=(0.0, 0.0, 0.0)):
    """
    Return (pose, info): the pose of scan's frame in reference's frame.

    reference and scan are (N, 2) points from to_points(). guess is where the scan's frame
    is thought to be, from the wheels. info has the number of pairs used, the RMS distance
    from each point to its line, and the weakest direction's strength: a small one means
    the place does not pin the match down along some direction, such as down a corridor.
    """
    lines = normals(reference)
    keep = np.isfinite(lines[:, 0])
    targets, lines = reference[keep], lines[keep]
    if len(targets) < MIN_PAIRS or len(scan) < MIN_PAIRS:
        raise ValueError('too few points to match')
    x, y, yaw = (float(v) for v in guess)
    for limit in PAIR_LIMITS:
        for _ in range(STEPS_PER_LIMIT):
            moved = transform(scan, (x, y, yaw))
            gaps = moved[:, None, :] - targets[None, :, :]
            nearest = np.einsum('ijk,ijk->ij', gaps, gaps).argmin(axis=1)
            offset = moved - targets[nearest]
            close = np.hypot(offset[:, 0], offset[:, 1]) < limit
            if close.sum() < MIN_PAIRS:
                raise ValueError(f'only {int(close.sum())} points within {limit} m')
            normal, offset, at = lines[nearest[close]], offset[close], moved[close]
            residual = np.einsum('ij,ij->i', normal, offset)
            # The point moves by (dx - dyaw * (py - y), dy + dyaw * (px - x)).
            lever = normal[:, 1] * (at[:, 0] - x) - normal[:, 0] * (at[:, 1] - y)
            jacobian = np.column_stack((normal[:, 0], normal[:, 1], lever))
            step = np.linalg.lstsq(jacobian, -residual, rcond=None)[0]
            x, y, yaw = x + step[0], y + step[1], yaw + step[2]
            if max(abs(step[0]), abs(step[1]), abs(step[2])) < CONVERGED:
                break
    strength = float(np.linalg.eigvalsh(jacobian.T @ jacobian)[0] / len(residual))
    info = {'pairs': int(len(residual)),
            'rms_m': float(np.sqrt(np.mean(residual ** 2))),
            'weakest_direction': strength}
    return (x, y, math.remainder(yaw, 2.0 * math.pi)), info
