"""
Frontier goals beyond the edge: the goal is moved from the frontier node to the node up to
BEYOND_M beyond it, into the unseen -- reached from it through valid edges (finite weight) over
nodes never seen, inside the mission area, not near a refused goal; the one furthest along the
direction robot -> frontier node. None of them: the frontier node stays the goal.

In the main code until 09-12 as frontier.FRONTIER_BEYOND_M / --frontier-beyond (off). Fake
missions (26-11): 1.0 m gave 40% fewer goals, the same area and time; 1.5 m put goals inside
obstacles not seen yet. Since 09-12 the main code has --frontier-side unseen (the first node
beyond what is seen, one edge): this variant goes further, along the direction of the robot.

    python3 varianti/run.py --with frontier_beyond -- --goals frontier ...
    VARIANTS=frontier_beyond GOALS=frontier tools/sim_missions.sh
"""
import numpy as np

from spot_explorer import config as P
from spot_explorer.mission import exploration, frontier, travel
from hook import replace

DESCRIPTION = "frontier goals: the goal up to BEYOND_M beyond the frontier node, into the unseen"
BEYOND_M = 1.0


def beyond(rules, start, rx, ry, global_map):
    """The node up to BEYOND_M beyond the frontier node start (see the module docstring)."""
    prm, env = rules.prm, rules.env
    sx, sy = (float(v) for v in prm.nodes[start])
    dx, dy = sx - rx, sy - ry
    n = float(np.hypot(dx, dy))
    if n < 1e-6 or global_map is None:
        return None
    ux, uy = dx / n, dy / n
    best, best_along = None, 0.0
    todo, seen = [start], {start}
    while todo:
        u = todo.pop()
        for v, w in prm.edges.get(u, ()):
            if v in seen or not np.isfinite(w):
                continue
            vx, vy = (float(c) for c in prm.nodes[v])
            if (float(np.hypot(vx - sx, vy - sy)) > BEYOND_M or not env.contains(vx, vy)
                    or global_map.is_seen(vx, vy, P.SEEN_RANGE_M)
                    or any(float(np.hypot(vx - qx, vy - qy)) <= exploration.GOAL_REFUSED_RADIUS_M
                           for qx, qy in rules.refused)):
                continue
            seen.add(v)
            todo.append(v)
            along = (vx - sx) * ux + (vy - sy) * uy
            if along > best_along:
                best, best_along = v, along
    return best


def apply():
    choose = frontier.FrontierRules.choose

    def choose_beyond(self, robot_xy, global_map, exclude=(), start_node=None):
        choice = choose(self, robot_xy, global_map, exclude=exclude, start_node=start_node)
        if choice is None:
            return None
        if start_node is not None and start_node in self.prm.nodes:
            rx, ry = (float(v) for v in self.prm.nodes[start_node])
        else:
            rx, ry = float(robot_xy[0]), float(robot_xy[1])
        b = beyond(self, choice.node, rx, ry, global_map)
        if b is None:
            return choice
        gx, gy = (float(v) for v in self.prm.nodes[b])
        fx, fy = choice.node_xy
        print(f"[VARIANTS] frontier beyond: goal node {b} at ({gx:.2f}, {gy:.2f}), "
              f"{float(np.hypot(gx - fx, gy - fy)):.2f} m beyond the frontier node {choice.node}")
        return travel.Choice(choice.length, b, (gx, gy))

    return replace(frontier.FrontierRules, 'choose', choose_beyond)
