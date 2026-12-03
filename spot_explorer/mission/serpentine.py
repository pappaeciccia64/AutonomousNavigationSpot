"""
Serpentine goals: the mission option `--goals serpentine`.

The goals are points laid out before the mission along a serpentine over the mission area:
strips STRIP_M apart, parallel to the robot's heading at power-on, walked back and forth
starting from the side of the area nearest to the robot, one point every STEP_M along each strip.
The next goal is the first point, in that order, whose surroundings (a disc of half a strip
around it) are still not seen for SEEN_FRACTION: a point whose area the robot has already seen
while walking is skipped, so the goal never goes to a place with nothing left to see. The same
test holds while the robot walks to the goal (goal_area, cells.goal_seen_fraction): as soon as
the disc is seen the goal is left and the next one prepared, as a cell seen is with the cells. The goal is
the graph node nearest to the point within SNAP_M that the robot can reach (a point inside an
obstacle moves to the free node beside it); with none the point is left for now and tried again
at the next choice.

Same interface as the frontier goals (mission/frontier.py, FrontierRules.choose): choose() gives
a cell_rules.Choice with the goal forced on the node, the mission loop is FrontierMission's, in
cruise the next goal is prepared by the planning thread while the robot walks, and the way to it
(cruise or GraphNav) is decided by mission/travel.py. The cells are only containers.

End: no point left with something to see that the robot can reach, or the area seen above
frontier.FRONTIER_END_SEEN.
"""
import numpy as np

from spot_explorer.mission import attempt_common, cell_rules, cells, frontier
from spot_explorer.perception import geometry
from spot_explorer.planning import edge_evaluation, roadmap
from spot_explorer.records import MISSION_STATS

STRIP_M = 2.0                       # distance between two strips of the serpentine
STEP_M = 2.0                        # distance between two points along a strip
SEEN_FRACTION = attempt_common.CELL_SEEN_FRACTION   # surroundings of a point seen this much: skipped
SNAP_M = 1.0                        # the goal node within this of the point


def area_frame(env):
    """(x0, x1, y0, y1) of the mission area in the grid frame (x ahead of the robot at power-on,
    y to its left, origin at the robot at power-on)."""
    cs, (r0, c0) = env.cell_size, env.start_cell
    return ((-c0 - 0.5) * cs, (env.cols - c0 - 0.5) * cs, (-r0 - 0.5) * cs, (env.rows - r0 - 0.5) * cs)


def to_world(env, gx, gy):
    """A point of the grid frame in the world frame."""
    c, s = np.cos(env.origin_yaw), np.sin(env.origin_yaw)
    return float(env.origin_x + gx * c - gy * s), float(env.origin_y + gx * s + gy * c)


def _stops(a, b, step):
    """Points from a to b (either way), the first and the last half a step inside, at most `step`
    apart, evenly spaced."""
    n = max(1, int(np.ceil((abs(b - a) - step) / step - 1e-9)) + 1) if abs(b - a) > step else 1
    if n == 1:
        return [(a + b) / 2.0]
    lo, hi = a + np.sign(b - a) * step / 2.0, b - np.sign(b - a) * step / 2.0
    return list(np.linspace(lo, hi, n))


def serpentine_points(env, strip_m=STRIP_M, step_m=STEP_M):
    """The goal points in visiting order, world frame: strips along x (the robot's heading at
    power-on), back and forth, from the side of the area nearest to the robot."""
    x0, x1, y0, y1 = area_frame(env)
    ys = _stops(y0, y1, strip_m) if abs(y0) <= abs(y1) else _stops(y1, y0, strip_m)
    fwd = abs(x0) <= abs(x1)                        # first strip from the end nearest to the robot
    pts = []
    for y in ys:
        xs = _stops(x0, x1, step_m) if fwd else _stops(x1, x0, step_m)
        pts += [to_world(env, x, y) for x in xs]
        fwd = not fwd
    return pts


def seen_fraction(global_map, x, y, radius):
    """Share of the disc of `radius` around (x, y) already observed (cells.disc_seen_fraction)."""
    return cells.disc_seen_fraction(global_map, x, y, radius)


class SerpentineRules:
    """The goal choice of the serpentine goals, with the choose() of frontier.FrontierRules."""

    def __init__(self, env, prm):
        self.env, self.prm = env, prm
        self.points = serpentine_points(env)
        self.first = 0                     # points before this are seen: never looked at again
        self.refused = []                  # (x, y) of the goals that failed
        self.last = None
        self.areas = {}                    # (x, y) of a goal node, rounded to the cm -> its point's disc

    def goal_area(self, x, y):
        """(x, y, radius) of the disc whose seen share chose the goal at (x, y) (its serpentine
        point and half a strip), None for a goal not chosen here: the same test decides, while
        walking, that the goal has nothing left to see (cells.goal_seen_fraction)."""
        return self.areas.get((round(float(x), 2), round(float(y), 2)))

    def refuse(self, x, y):
        self.refused.append((float(x), float(y)))

    def _goal_node(self, px, py, global_map, reached):
        """The node nearest to (px, py) within SNAP_M, reachable (in `reached`, a Dijkstra search
        from the robot) and not occupied in the global map; None if none."""
        best, best_d = None, SNAP_M
        for i in reached:
            if i == edge_evaluation.TEMP_NODE or i not in self.prm.nodes:
                continue
            nx, ny = self.prm.nodes[i]
            d = float(np.hypot(nx - px, ny - py))
            if d <= best_d and not (global_map is not None and global_map.occupied_many(
                    np.array([nx]), np.array([ny]), geometry.PRM_EDGE_SAFETY_MARGIN_M)[0]):
                best, best_d = i, d
        return best

    def choose(self, robot_xy, global_map, sampler=None, waypoints=None, exclude=(), start_node=None):
        """The first point in order with something left to see, as a cell_rules.Choice with the
        goal forced on its node; None if no point is left that the robot can reach. start_node: the
        search starts from this node (in cruise, the node the robot walks to)."""
        prm, env = self.prm, self.env
        x, y = float(robot_xy[0]), float(robot_xy[1])
        excl = {tuple(int(v) for v in c) for c in (exclude or ())}
        start = start_node if start_node is not None else prm.anchor_node(
            x, y, global_map, geometry.PRM_EDGE_SAFETY_MARGIN_M,
            ignore_near_m=roadmap.ANCHOR_IGNORE_NEAR_M, connected_first=True)
        if start is None:
            return None
        prm.set_allowed_nodes(None)            # paths not limited to explored cells
        dist, _parents, _end = prm.costs_from(start, route=True)
        radius = STRIP_M / 2.0
        skipped = 0
        for k in range(self.first, len(self.points)):
            px, py = self.points[k]
            if seen_fraction(global_map, px, py, radius) >= SEEN_FRACTION:
                if k == self.first:
                    self.first += 1            # seen, and every point before it too: done for good
                skipped += 1
                continue
            if any(float(np.hypot(px - rx, py - ry)) <= frontier.FRONTIER_REFUSED_RADIUS_M for rx, ry in self.refused):
                continue
            node = self._goal_node(px, py, global_map, dist)
            if node is None:
                continue                       # nothing reachable near it now: tried again later
            gx, gy = (float(v) for v in prm.nodes[node])
            row, col = (int(v) for v in env.get_cell_from_world(gx, gy))
            if (row, col) in excl:
                continue
            env._forced_goal = (row, col, gx, gy)
            self.areas[(round(gx, 2), round(gy, 2))] = (float(px), float(py), radius)
            self.last = (node, gx, gy, float(dist[node]), k)
            MISSION_STATS['serpentine_goals'] = MISSION_STATS.get('serpentine_goals', 0) + 1
            print(f"[SERPENTINE] Goal: point {k + 1} of {len(self.points)} ({px:.2f}, {py:.2f}), node {node} at "
                  f"({gx:.2f}, {gy:.2f}) in cell ({row},{col}), cost {dist[node]:.2f} from "
                  + (f"node {start_node} (where the robot is going)" if start_node is not None else "the robot")
                  + f"; {skipped} points before it already seen.")
            return cell_rules.Choice(row, col, 0, dist[node], None, None, node, (gx, gy))
        return None

    def explain_end(self, attempts):
        pass


class SerpentineMission(frontier.FrontierMission):
    """exploration.Mission with the goals along the serpentine (see the module docstring), the
    loop of frontier.FrontierMission."""
    TAG, STAT, GOAL_MODE = 'SERPENTINE', 'serpentine', 'serpentine'
    NONE_LEFT = "no point left with something to see that the robot can reach"

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.prm.set_route_line(serpentine_points(self.env))

    def make_rules(self):
        return SerpentineRules(self.env, self.prm)

    def intro(self):
        n = len(serpentine_points(self.env))
        return (f"Goals along the serpentine: {n} points, strips {STRIP_M:g} m apart, one every {STEP_M:g} m, "
                f"in order; a point whose surroundings ({STRIP_M / 2:g} m) are seen for "
                f"{100 * SEEN_FRACTION:.0f}% is skipped; the goal on the reachable node within {SNAP_M:g} m; "
                f"end at {100 * frontier.FRONTIER_END_SEEN:.0f}% of the area seen.")
