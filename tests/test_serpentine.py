#!/usr/bin/env python3
"""
Serpentine goals (`run_mission.py --goals serpentine`, mission/serpentine.py) without the robot.

    python3 tests/test_serpentine.py

On a lattice graph (0.5 m) over a 6 x 6 m area, nothing seen yet:
  1. the first goal is the first point of the serpentine, on its nearest node;
  2. a goal refused (failed, as exploration and attempt_cruise._on_no_path do) is never chosen
     again, also when its point is inside an obstacle and the goal node is far from the point
     (up to SNAP_M): the case where goals fail;
  3. one failure per point: after its goal is refused the point is given up, the next goal is
     on the next point (not on another node around the same point);
  4. a refused goal is avoided by the other points too: a point whose nearest node is near a
     refused goal takes another node beyond exploration.GOAL_REFUSED_RADIUS_M of it.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

import numpy as np                                                   # noqa: E402
from spot_explorer.mission import area, exploration, serpentine     # noqa: E402
from spot_explorer.planning import roadmap                           # noqa: E402

FAILS = []
R = exploration.GOAL_REFUSED_RADIUS_M


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


class NothingSeen:
    """A global map with nothing seen and nothing occupied."""
    def seen_many(self, xs, ys, range_m):
        return np.zeros(np.shape(xs), dtype=bool)

    def occupied_many(self, xs, ys, margin):
        return np.zeros(np.shape(xs), dtype=bool)


def lattice(env, hole=None, hole_r=0.0):
    """Nodes every 0.5 m over the area, none within hole_r of `hole` (an obstacle), edges of
    0.5 m between neighbours."""
    prm = roadmap.PRM()
    x0, x1, y0, y1 = env.extent
    ids = {}
    for x in np.arange(x0 + 0.25, x1, 0.5):
        for y in np.arange(y0 + 0.25, y1, 0.5):
            wx, wy = env.to_world(x, y)
            if hole is not None and np.hypot(wx - hole[0], wy - hole[1]) < hole_r:
                continue
            ids[(round(wx, 2), round(wy, 2))] = len(ids)
            prm.add_node(ids[(round(wx, 2), round(wy, 2))], wx, wy)
    for (x, y), a in ids.items():
        for dx, dy in ((0.5, 0.0), (0.0, 0.5)):
            b = ids.get((round(x + dx, 2), round(y + dy, 2)))
            if b is not None:
                prm.edges[a].append((b, 0.5))
                prm.edges[b].append((a, 0.5))
    return prm


def choose(rules, prm, robot=(0.0, 0.0)):
    start = min(prm.nodes, key=lambda i: np.hypot(prm.nodes[i][0] - robot[0], prm.nodes[i][1] - robot[1]))
    return rules.choose(robot, NothingSeen(), start_node=start)


def far(a, b):
    return float(np.hypot(a[0] - b[0], a[1] - b[1]))


def main():
    env = area.MissionArea.for_start(6.0, 6.0)
    pts = serpentine.serpentine_points(env)

    print("== the first goal: first point of the serpentine ==")
    prm = lattice(env)
    rules = serpentine.SerpentineRules(env, prm)
    c = choose(rules, prm)
    check(c is not None and far(c.node_xy, pts[0]) <= 0.40,
          f"goal {None if c is None else c.node_xy} on point 0 {pts[0]}")

    print("== a refused goal near its point: not chosen again, its point given up ==")
    rules.refuse(*c.node_xy)
    again = choose(rules, prm)
    check(again is not None and far(again.node_xy, c.node_xy) > R,
          f"next goal {None if again is None else again.node_xy}, beyond {R} m of the refused one")
    check(again is not None and far(again.node_xy, pts[1]) <= 0.40,
          f"on point 1 {pts[1]} (point 0 given up)")

    print("== point 1 inside an obstacle: the goal node far from it, refused, chosen again? ==")
    hole = pts[1]
    prm = lattice(env, hole=hole, hole_r=0.70)
    rules = serpentine.SerpentineRules(env, prm)
    rules.reached.add(0)                     # point 0 done: the next is point 1
    c = choose(rules, prm)
    d_point = None if c is None else far(c.node_xy, hole)
    check(c is not None and R < d_point <= serpentine.SNAP_M,
          f"goal of point 1 on a node {d_point if d_point is None else round(d_point, 2)} m from it "
          f"(beyond {R}, within SNAP_M {serpentine.SNAP_M})")
    rules.refuse(*c.node_xy)                # it failed: refused for the rest of the mission
    c = choose(rules, prm)
    near = [r for r in rules.refused if c is not None and far(c.node_xy, r) <= R]
    k = None if c is None else rules.point_of.get((round(c.node_xy[0], 2), round(c.node_xy[1], 2)))
    check(c is not None and not near and k == 2,
          f"next goal {None if c is None else c.node_xy} on point {k} (the next one), "
          f"{'NEAR a refused goal' if near else 'not near a refused goal'}")

    print("== a refused goal avoided by the other points too ==")
    prm = lattice(env)
    rules = serpentine.SerpentineRules(env, prm)
    rules.reached.add(0)
    near1 = min(prm.nodes, key=lambda i: far(prm.nodes[i], pts[1]))
    rules.refused.append(tuple(float(v) for v in prm.nodes[near1]))   # refused while going to another point
    c = choose(rules, prm)
    k = None if c is None else rules.point_of.get((round(c.node_xy[0], 2), round(c.node_xy[1], 2)))
    d = None if c is None else far(c.node_xy, prm.nodes[near1])
    check(c is not None and k == 1 and d > R,
          f"point 1 on another node {None if c is None else c.node_xy}, {d if d is None else round(d, 2)} m "
          f"from the refused one")

    print()
    print("FAILED: " + "; ".join(FAILS) if FAILS else "ALL OK")
    sys.exit(1 if FAILS else 0)


if __name__ == '__main__':
    main()
