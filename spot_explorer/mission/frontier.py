"""
Frontier goals: the mission option `--goals frontier` (the default is `--goals serpentine`).

One Dijkstra search from the robot stops at the first frontier node it settles, i.e. the
frontier node that is cheapest to reach with the usual costs of the path (edges, the obstacle
cost of the nodes), and the robot goes there. No route over the area (the serpentine has one:
an exploration that follows a line is the serpentine's). Frontier node: a node of the graph
inside the mission area, seen free in the global map, with a valid edge towards a node never
seen. Being seen, its distance to the obstacles is known: the cheapest frontier node is not one
squeezed against a box.

Which side of the frontier (FRONTIER_SIDE, --frontier-side): 'seen' as above, or 'unseen' = a
node never seen with a valid edge from a node seen free (the first node beyond what is seen).

The attempt (goal_attempt -> cruise) goes to the node: FrontierRules.choose gives it as a
travel.Choice. In cruise the planning thread prepares the next goal with the same choose(),
and the robot goes from one frontier goal to the next without stopping. A goal with no path
is refused for the rest of the mission (refuse, from attempt_cruise._on_no_path too).

End (the loop of exploration.Mission): no frontier node reachable, or the mission area seen
above exploration.GOALS_END_SEEN.
With Spot's local grids (~4 m) the frontier is ~2 m ahead: short goals. With a wider window
(a lidar, a simulator) the goals get longer.
"""
import numpy as np

from spot_explorer import config as P
from spot_explorer.mission import exploration, travel
from spot_explorer.records import stat_add
from spot_explorer import missionLog as ML

FRONTIER_MIN_DIST_M = 0.75        # a frontier node nearer than this to the robot is not a goal
# Which side of the frontier the goal is on (--frontier-side): 'seen' = a node seen free with a
# valid edge towards a node never seen (Yamauchi 1997: known free next to unknown); 'unseen' =
# a node never seen with a valid edge from a node seen free (the first node beyond what is seen:
# longer goals, but the node may turn out inside an obstacle once seen: the cruise then leaves it).
FRONTIER_SIDES = ('seen', 'unseen')
FRONTIER_SIDE = 'seen'


def frontier_nodes(prm, gmap, env, side=None):
    """The frontier nodes inside the mission area, on the side FRONTIER_SIDE (or side): 'seen' =
    seen free, with a valid edge (finite weight) towards a node never seen; 'unseen' = never
    seen, with a valid edge from a node seen free. Seen: config.SEEN_RANGE_M
    (GlobalGrid.seen_many)."""
    side = FRONTIER_SIDE if side is None else side
    ids = [i for i in prm.nodes if env.contains(*prm.nodes[i])]
    if not ids or gmap is None:
        return set()
    xy = np.array([prm.nodes[i] for i in ids], dtype=float)
    seen = dict(zip(ids, gmap.seen_many(xy[:, 0], xy[:, 1], P.SEEN_RANGE_M)))
    occ = dict(zip(ids, gmap.occupied_many(xy[:, 0], xy[:, 1], 0.0)))

    def seen_free(j):
        if j in seen:
            return seen[j] and not occ[j]
        x, y = prm.nodes[j]
        return gmap.is_seen(x, y, P.SEEN_RANGE_M) and not gmap.occupied_many([x], [y], 0.0)[0]

    def never_seen(j):
        return not (seen[j] if j in seen else gmap.is_seen(*prm.nodes[j], P.SEEN_RANGE_M))

    if side == 'seen':
        here, there = seen_free, never_seen
    else:
        here, there = never_seen, seen_free
    return {i for i in ids if here(i)
            and any(np.isfinite(w) and there(j) for j, w in prm.edges.get(i, ()))}


class FrontierRules:
    """The goal choice of the frontier goals (choose(): used by the mission and, in cruise, by
    the planning thread to prepare the next goal; the same as serpentine.SerpentineRules)."""

    def __init__(self, env, prm):
        self.env, self.prm = env, prm
        self.refused = []                  # (x, y) of the goals that failed

    def refuse(self, x, y):
        self.refused.append((float(x), float(y)))

    def done(self, x, y):
        """The goal at (x, y) done: nothing to remember, the frontier moves by itself."""

    def choose(self, robot_xy, global_map, exclude=(), start_node=None):
        """The first frontier node a Dijkstra search from the robot settles, as a travel.Choice;
        None if none. Not within exploration.GOAL_REFUSED_RADIUS_M of a refused goal or of a point
        in exclude (goals left in this attempt). start_node: the search starts from this node
        instead (in cruise, the node the robot walks to, where the path to the new goal starts:
        attempt_cruise._prepare_next_goal), FRONTIER_MIN_DIST_M measured from it."""
        prm, env = self.prm, self.env
        if start_node is not None and start_node in prm.nodes:
            x, y = (float(v) for v in prm.nodes[start_node])
        else:
            start_node = None
            x, y = float(robot_xy[0]), float(robot_xy[1])
        avoid = list(self.refused) + [tuple(float(v) for v in p) for p in (exclude or ())]
        r = exploration.GOAL_REFUSED_RADIUS_M

        def usable(i):
            nx, ny = prm.nodes[i]
            return (float(np.hypot(nx - x, ny - y)) >= FRONTIER_MIN_DIST_M
                    and all(float(np.hypot(nx - ax, ny - ay)) > r for ax, ay in avoid))
        front = {i for i in frontier_nodes(prm, global_map, env) if usable(i)}
        if not front:
            return None
        start = start_node if start_node is not None else prm.anchor_robot(x, y, global_map)
        if start is None:
            return None
        dist, _parents, end = prm.costs_from(start, stop=lambda u: u in front)
        if end is None:
            return None
        gx, gy = (float(v) for v in prm.nodes[end])
        stat_add('frontier_goals')
        ML.frontier_goal(end, gx, gy, dist[end], start_node, len(front))
        return travel.Choice(dist[end], end, (gx, gy))


class FrontierMission(exploration.Mission):
    """exploration.Mission with the goals from the frontier (see the module docstring)."""
    TAG, STAT, GOAL_MODE = 'FRONTIER', 'frontier', 'frontier'
    NONE_LEFT = "no frontier node reachable"

    def make_rules(self):
        return FrontierRules(self.env, self.prm)

    def intro(self):
        end = 100 * exploration.GOALS_END_SEEN
        return (f"Goals from the frontier ({FRONTIER_SIDE} side): the frontier node cheapest to "
                f"reach for a Dijkstra search from the robot; end at {end:.0f}% of the area seen.")
