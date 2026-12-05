"""
planar.py -- plane geometry used everywhere: angles, segments, broken lines.

One function per question, so that every module answers it the same way (and a threshold
compared with it means the same thing everywhere). Where the robot is ALONG a path is
motion.path_progress (it has the rule for a node passed); this module has only the geometry.
"""
import numpy as np


def wrap(a):
    """The angle a (rad) in (-pi, pi]."""
    return float(np.arctan2(np.sin(a), np.cos(a)))


def angle_diff(a, b):
    """a - b (rad) in (-pi, pi]: the signed rotation from heading b to heading a."""
    return wrap(a - b)


def to_world(ax, ay, ox, oy, yaw):
    """A point (ax, ay) of a frame with origin (ox, oy) and heading yaw, in the world frame
    (arrays too)."""
    c, s = np.cos(yaw), np.sin(yaw)
    return ox + ax * c - ay * s, oy + ax * s + ay * c


def rotate(dx, dy, yaw):
    """The vector (dx, dy) in a frame turned by yaw: (along, across) that heading (arrays too)."""
    c, s = np.cos(yaw), np.sin(yaw)
    return dx * c + dy * s, -dx * s + dy * c


def to_local(x, y, ox, oy, yaw):
    """A world point (x, y) in the frame with origin (ox, oy) and heading yaw (arrays too)."""
    return rotate(x - ox, y - oy, yaw)


def segment_param(x, y, ax, ay, bx, by):
    """Where the projection of (x, y) falls on the line A -> B: 0 at A, 1 at B (not clipped)."""
    abx, aby = bx - ax, by - ay
    return ((x - ax) * abx + (y - ay) * aby) / max(abx * abx + aby * aby, 1e-12)


def distance_to_segment(x, y, ax, ay, bx, by):
    """Distance of (x, y) from the segment A -> B."""
    t = float(np.clip(segment_param(x, y, ax, ay, bx, by), 0.0, 1.0))
    return float(np.hypot(x - ax - t * (bx - ax), y - ay - t * (by - ay)))


def distance_from_polyline(x, y, xy):
    """Distance of (x, y) from the broken line through the points xy (one point: from it)."""
    if len(xy) == 1:
        return float(np.hypot(x - xy[0][0], y - xy[0][1]))
    return min(distance_to_segment(x, y, ax, ay, bx, by) for (ax, ay), (bx, by) in zip(xy, xy[1:]))


def polyline_length(xy):
    """Length of the broken line through the points xy."""
    return float(sum(np.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(xy, xy[1:])))
