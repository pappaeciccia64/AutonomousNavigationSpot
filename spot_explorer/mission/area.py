"""
area.py -- the mission area: a rectangle fixed on the robot pose at power-on.

The area frame: origin at the robot at power-on, x its forward direction then (the LENGTH of the
area), y its left (the WIDTH). The rectangle is (x0, x1, y0, y1) in that frame.

The POINTS of the area are a regular set, POINT_SPACING_M apart: along each axis the first and
the last are half a spacing inside the border, the others evenly spaced between them, at most
POINT_SPACING_M apart (axis_stops). They are the goals of the serpentine (mission/serpentine.py),
the fixed nodes of the mission graph (planning/mission_graph.py), and the robot stands on one of
them at power-on: so it is half a spacing (1 m) inside the borders near it. Until 03-12-2026 the
area was a grid of 2 m cells, the robot at the centre of one, and the points were the cell
centres: with sides multiple of 2 m the points, the area and the graph are the same as then.

Where the robot stands (START_POSITIONS, config.MISSION_START_POSITION), looking at the area
from above with the robot's forward direction up:

    top-left       top-centre     top-right          ^ forward (x)
    centre-left    centre         centre-right       |
    bottom-left    bottom-centre  bottom-right  <----+ left (y)

'bottom-right': the area opens ahead and to the left of the robot. 'top-...' puts the area
BEHIND the robot, '...-left' to its right. 'centre' with an even number of points along an axis:
the point n//2 (the more ahead / more to the left of the two central ones).
"""
import numpy as np

POINT_SPACING_M = 2.0

START_POSITIONS = (
    'bottom-right', 'bottom-left', 'top-right', 'top-left', 'centre',
    'bottom-centre', 'top-centre', 'centre-right', 'centre-left',
)
_START_ALIASES = {'centre-centre': 'centre', 'center': 'centre'}


def axis_stops(a, b, step=POINT_SPACING_M):
    """Points from a to b (either way), the first and the last half a step inside, at most `step`
    apart, evenly spaced; one in the middle if the side is not longer than step."""
    n = max(1, int(np.ceil((abs(b - a) - step) / step - 1e-9)) + 1) if abs(b - a) > step else 1
    if n == 1:
        return [(a + b) / 2.0]
    lo, hi = a + np.sign(b - a) * step / 2.0, b - np.sign(b - a) * step / 2.0
    return list(np.linspace(lo, hi, n))


def start_name(position):
    """The normalized name of a start position ('bottom right', 'center' -> 'bottom-right',
    'centre'). ValueError if unknown."""
    text = str(position).strip().lower().replace(' ', '-').replace('_', '-').replace('center', 'centre')
    text = _START_ALIASES.get(text, text)
    if text not in START_POSITIONS:
        raise ValueError(f"starting position {position!r} unknown: one of {', '.join(START_POSITIONS)}")
    return text


def _start_index(where, n):
    """Index of the robot's point along one axis: 'bottom'/'right' = 0 (the area ahead / to the
    left), 'top'/'left' = n-1, 'centre' = n//2."""
    if where in ('bottom', 'right'):
        return 0
    if where in ('top', 'left'):
        return n - 1
    return n // 2


class MissionArea:
    """The mission rectangle (x0, x1, y0, y1) in the area frame, and the pose of that frame in
    the world (set_origin, at power-on). Besides the geometry the mission keeps its running
    state on this object (env._goal_rules, env._chain_choice, ...)."""

    def __init__(self, x0, x1, y0, y1, start='bottom-right'):
        if not (x1 > x0 and y1 > y0):
            raise ValueError(f"empty mission area ({x0}, {x1}, {y0}, {y1})")
        self.x0, self.x1, self.y0, self.y1 = float(x0), float(x1), float(y0), float(y1)
        self.start = start
        self.origin_x = self.origin_y = self.origin_yaw = 0.0

    @classmethod
    def for_start(cls, length_m, width_m, start='bottom-right'):
        """The area length_m (ahead) x width_m (to the left) with the robot on the point of
        position `start` (START_POSITIONS)."""
        if length_m <= 0 or width_m <= 0:
            raise ValueError("the length and the width of the mission area must be positive")
        name = start_name(start)
        vert, horiz = ('centre', 'centre') if name == 'centre' else name.split('-')
        xs, ys = axis_stops(0.0, float(length_m)), axis_stops(0.0, float(width_m))
        rx, ry = xs[_start_index(vert, len(xs))], ys[_start_index(horiz, len(ys))]
        return cls(-rx, float(length_m) - rx, -ry, float(width_m) - ry, name)

    @property
    def length(self):
        return self.x1 - self.x0

    @property
    def width(self):
        return self.y1 - self.y0

    @property
    def extent(self):
        """(x0, x1, y0, y1) in the area frame."""
        return self.x0, self.x1, self.y0, self.y1

    def set_origin(self, x, y, yaw=0.0):
        """Fix the area on the robot pose at power-on (world frame)."""
        self.origin_x, self.origin_y, self.origin_yaw = float(x), float(y), float(yaw)

    def to_world(self, ax, ay):
        """A point of the area frame in the world frame."""
        c, s = np.cos(self.origin_yaw), np.sin(self.origin_yaw)
        return float(self.origin_x + ax * c - ay * s), float(self.origin_y + ax * s + ay * c)

    def to_area(self, x, y):
        """A world point in the area frame."""
        dx, dy = x - self.origin_x, y - self.origin_y
        c, s = np.cos(self.origin_yaw), np.sin(self.origin_yaw)
        return dx * c + dy * s, -dx * s + dy * c

    def contains(self, x, y):
        """True if the world point (x, y) is inside the area, borders included (arrays too)."""
        ax, ay = self.to_area(x, y)
        return (ax >= self.x0) & (ax <= self.x1) & (ay >= self.y0) & (ay <= self.y1)

    def point_axes(self):
        """(xs, ys) of the points of the area, area frame, each in increasing order."""
        return axis_stops(self.x0, self.x1), axis_stops(self.y0, self.y1)

    def corners(self):
        """The four corners in the world frame, in order around the area."""
        return [self.to_world(ax, ay) for ax, ay in
                ((self.x0, self.y0), (self.x1, self.y0), (self.x1, self.y1), (self.x0, self.y1))]

    def describe(self):
        """'14 x 16 m (ahead x to the left), robot bottom-right: 1 m from the back, 1 m from the right'."""
        return (f"{self.length:g} x {self.width:g} m (ahead x to the left), robot {self.start}: "
                f"{-self.x0:g} m from the back border, {self.x1:g} ahead, "
                f"{-self.y0:g} from the right border, {self.y1:g} to the left")
