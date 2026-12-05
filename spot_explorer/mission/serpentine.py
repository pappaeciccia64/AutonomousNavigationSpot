"""
Serpentine goals: the mission option `--goals serpentine`.

The goals are the points of the mission area (area.py: every area.POINT_SPACING_M, the first half
a spacing inside the border; they are also the fixed nodes of the graph) visited along a
serpentine: strips parallel to the robot's heading at power-on, walked back and forth starting
from the side of the area nearest to the robot.
The next goal is the first point, in that order, whose surroundings (a disc of half a strip
around it) are still not seen for SEEN_FRACTION: a point whose area the robot has already seen
while walking is skipped, so the goal never goes to a place with nothing left to see. The same
test holds while the robot walks to the goal (goal_area, attempt_common.goal_seen_fraction): as
soon as the disc is seen the goal is left and the next one prepared. The goal is
the graph node nearest to the point within SNAP_M that the robot can reach (a point inside an
obstacle moves to the free node beside it); with none the point is left for now and tried again
at the next choice.

Same interface as the frontier goals (mission/frontier.py, FrontierRules.choose): choose() gives
a travel.Choice with the goal on the node, the mission loop is FrontierMission's, in
cruise the next goal is prepared by the planning thread while the robot walks, and the way to it
(cruise or GraphNav) is decided by mission/travel.py.

End: no point left with something to see that the robot can reach, or the area seen above
frontier.FRONTIER_END_SEEN.
"""
import numpy as np

from spot_explorer.mission import area, attempt_common, frontier, travel
from spot_explorer.perception import geometry
from spot_explorer.planning import edge_evaluation, roadmap
from spot_explorer.records import stat_add
from spot_explorer import missionLog as ML

STRIP_M = area.POINT_SPACING_M      # the most between two strips (area.axis_stops); half of it: the disc of a point
SEEN_FRACTION = attempt_common.GOAL_SEEN_FRACTION   # surroundings of a point seen this much: skipped
SNAP_M = 1.0                        # the goal node within this of the point


def serpentine_points(env):
    """The goal points in visiting order, world frame: the points of the area (env.point_axes),
    strips along x (the robot's heading at power-on), back and forth, from the side of the area
    nearest to the robot."""
    xs, ys = env.point_axes()
    if abs(env.y0) > abs(env.y1):
        ys = ys[::-1]
    fwd = abs(env.x0) <= abs(env.x1)                # first strip from the end nearest to the robot
    pts = []
    for y in ys:
        pts += [env.to_world(x, y) for x in (xs if fwd else xs[::-1])]
        fwd = not fwd
    return pts


class SerpentineRules:
    """The goal choice of the serpentine goals, with the choose() of frontier.FrontierRules."""

    def __init__(self, env, prm, points=None):
        self.env, self.prm = env, prm
        self.points = serpentine_points(env) if points is None else points
        self.first = 0                     # points before this are seen or done: never looked at again
        self.reached = set()               # indices of the points whose goal was done
        self.refused = []                  # (x, y) of the goals that failed
        self.given_up = set()              # indices of the points whose goal failed: not tried again
        self.areas = {}                    # (x, y) of a goal node, rounded to the cm -> its point's disc
        self.point_of = {}                 # (x, y) of a goal node, rounded to the cm -> its point's index

    def goal_area(self, x, y):
        """(x, y, radius) of the disc whose seen share chose the goal at (x, y) (its serpentine
        point and half a strip), None for a goal not chosen here: the same test decides, while
        walking, that the goal has nothing left to see (attempt_common.goal_seen_fraction)."""
        return self.areas.get((round(float(x), 2), round(float(y), 2)))

    def refuse(self, x, y):
        """The goal at (x, y) failed: no goal within frontier.FRONTIER_REFUSED_RADIUS_M of it, and
        its point given up (one failure per point: a point inside an obstacle would otherwise
        give a goal on another node around it after each failure)."""
        self.refused.append((float(x), float(y)))
        k = self.point_of.get((round(float(x), 2), round(float(y), 2)))
        if k is not None:
            self.given_up.add(k)

    def done(self, x, y):
        """The goal at (x, y) done: its point is done for good, also if its disc is not seen
        enough (a point inside an obstacle, the goal on a node up to SNAP_M from it: with
        config.SEEN_RANGE_M part of the disc may stay unseen from there)."""
        k = self.point_of.get((round(float(x), 2), round(float(y), 2)))
        if k is not None:
            self.reached.add(k)

    def _goal_node(self, px, py, global_map, dist, avoid):
        """The node nearest to (px, py) within SNAP_M, reachable (in `dist`, the costs of a
        Dijkstra search from the robot), not occupied in the global map and not within
        frontier.FRONTIER_REFUSED_RADIUS_M of a point of `avoid` (goals refused or left);
        None if none."""
        best, best_d = None, SNAP_M
        for i in dist:
            if i == edge_evaluation.TEMP_NODE or i not in self.prm.nodes:
                continue
            nx, ny = self.prm.nodes[i]
            d = float(np.hypot(nx - px, ny - py))
            if d > best_d or any(float(np.hypot(nx - ax, ny - ay)) <= frontier.FRONTIER_REFUSED_RADIUS_M
                                 for ax, ay in avoid):
                continue
            if not (global_map is not None and global_map.occupied_many(
                    np.array([nx]), np.array([ny]), geometry.PRM_EDGE_SAFETY_MARGIN_M)[0]):
                best, best_d = i, d
        return best

    def choose(self, robot_xy, global_map, exclude=(), start_node=None):
        """The first point in order with something left to see, as a travel.Choice with the
        goal on its node; None if no point is left that the robot can reach. The goal node is
        not within frontier.FRONTIER_REFUSED_RADIUS_M of a refused goal (refuse) or of a point in
        exclude (goals left in this attempt), as with the frontier: the point takes another
        node, or waits.
        start_node: the search starts from this node (in cruise, the node the robot walks to)."""
        prm = self.prm
        x, y = float(robot_xy[0]), float(robot_xy[1])
        avoid = list(self.refused) + [tuple(float(v) for v in p) for p in (exclude or ())]
        start = start_node if start_node is not None else prm.anchor_node(
            x, y, global_map, geometry.PRM_EDGE_SAFETY_MARGIN_M,
            ignore_near_m=roadmap.ANCHOR_IGNORE_NEAR_M, connected_first=True)
        if start is None:
            return None
        dist, _parents, _end = prm.costs_from(start, route=True)
        radius = STRIP_M / 2.0
        skipped = 0
        for k in range(self.first, len(self.points)):
            px, py = self.points[k]
            if k in self.reached or k in self.given_up or (
                    attempt_common.disc_seen_fraction(global_map, px, py, radius) >= SEEN_FRACTION):
                if k == self.first:
                    self.first += 1            # seen, done or given up, and every point before it too: for good
                skipped += 1
                continue
            node = self._goal_node(px, py, global_map, dist, avoid)
            if node is None:
                continue                       # nothing reachable near it now: tried again later
            gx, gy = (float(v) for v in prm.nodes[node])
            self.areas[(round(gx, 2), round(gy, 2))] = (float(px), float(py), radius)
            self.point_of[(round(gx, 2), round(gy, 2))] = k
            stat_add('serpentine_goals')
            ML.serpentine_goal(k, len(self.points), px, py, node, gx, gy, dist[node], start_node, skipped)
            return travel.Choice(dist[node], node, (gx, gy))
        return None


class SerpentineMission(frontier.FrontierMission):
    """exploration.Mission with the goals along the serpentine (see the module docstring), the
    loop of frontier.FrontierMission."""
    TAG, STAT, GOAL_MODE = 'SERPENTINE', 'serpentine', 'serpentine'
    NONE_LEFT = "no point left with something to see that the robot can reach"

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.points = serpentine_points(self.env)
        self.prm.set_route_line(self.points)

    def make_rules(self):
        return SerpentineRules(self.env, self.prm, self.points)

    def intro(self):
        n = len(self.points)
        xs, ys = self.env.point_axes()
        gap = lambda v: f"{v[1] - v[0]:.2f}" if len(v) > 1 else "-"
        return (f"Goals along the serpentine: {n} points, strips {gap(ys)} m apart, one every {gap(xs)} m "
                f"(at most {area.POINT_SPACING_M:g}), "
                f"in order; a point whose surroundings ({STRIP_M / 2:g} m) are seen for "
                f"{100 * SEEN_FRACTION:.0f}% is skipped; the goal on the reachable node within {SNAP_M:g} m; "
                f"end at {100 * frontier.FRONTIER_END_SEEN:.0f}% of the area seen.")
