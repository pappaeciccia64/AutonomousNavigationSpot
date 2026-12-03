#!/usr/bin/env python3
"""
Frontier goals (`run_mission.py --goals frontier`, mission/frontier.py) without the robot.

    python3 tests/test_frontier.py

  1. frontier_nodes on a small lattice with a fake global map: only the nodes seen, free,
     with an edge towards a node never seen;
  2. the route of the visit as a cost (PRM.set_route_line): zero on the line, growing with the
     distance, saturated; none without a line (the cells' path search is unchanged);
  3. the goal left in an attempt (choose's exclude): the next choice is another node, beyond
     FRONTIER_REFUSED_RADIUS_M of it;
  4. the whole fake mission of tests/test_mission.py (world A, in cruise) with --goals
     frontier: it ends by itself, sees most of the area, goes from one frontier goal to the
     next while walking, no traceback; the option is in the log.
"""
import contextlib
import io
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

import numpy as np                                                   # noqa: E402
from spot_explorer.mission import frontier, travel       # noqa: E402
from spot_explorer.planning import roadmap                           # noqa: E402

FAILS = []


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


class FakeMap:
    """Seen: x < 2 m; occupied: the node at (1.0, 1.0)."""
    def known_many(self, xs, ys):
        return np.asarray(xs) < 2.0

    def is_known(self, x, y):
        return x < 2.0

    def seen_many(self, xs, ys, range_m):
        return self.known_many(xs, ys)

    def is_seen(self, x, y, range_m):
        return self.is_known(x, y)

    def occupied_many(self, xs, ys, margin):
        return (np.abs(np.asarray(xs) - 1.0) < 1e-6) & (np.abs(np.asarray(ys) - 1.0) < 1e-6)


class FakeEnv:
    """A 20 x 20 m mission area from (-1, -1)."""
    def contains(self, x, y):
        return -1.0 <= x <= 19.0 and -1.0 <= y <= 19.0


def lattice():
    prm = roadmap.PRM()
    ids = {}
    for i in range(9):
        for j in range(5):
            ids[(i, j)] = len(ids)
            prm.add_node(ids[(i, j)], i * 0.5, j * 0.5)
    for (i, j), a in ids.items():
        for di, dj in ((1, 0), (0, 1)):
            b = ids.get((i + di, j + dj))
            if b is not None:
                prm.edges[a].append((b, 0.5))
                prm.edges[b].append((a, 0.5))
    return prm, ids


def units():
    print("== frontier nodes on a lattice, seen up to x = 2 m ==")
    prm, ids = lattice()
    f = frontier.frontier_nodes(prm, FakeMap(), FakeEnv())
    xs = sorted({prm.nodes[n][0] for n in f})
    check(xs == [1.5], f"frontier nodes on the last seen column x = 1.5 m ({xs})")
    check(ids[(2, 2)] not in f, "a node inside the seen area is not frontier")
    prm.edges[ids[(3, 1)]] = [(n, w if n != ids[(4, 1)] else float('inf')) for n, w in prm.edges[ids[(3, 1)]]]
    f2 = frontier.frontier_nodes(prm, FakeMap(), FakeEnv())
    check(ids[(3, 1)] not in f2, "a node whose only edge towards the unseen is vetoed is not frontier")

    print("== the route of the visit as a cost ==")
    prm, ids = lattice()
    check(prm._route_cost(ids[(4, 4)]) == 0.0, "no line: no route cost")
    prm.set_route_line([(0.0, 0.0), (4.0, 0.0)])
    on, half, far = prm._route_cost(ids[(4, 0)]), prm._route_cost(ids[(4, 1)]), prm._route_cost(ids[(4, 4)])
    check(on == 0.0 and abs(half - 0.5 * roadmap.ROUTE_WEIGHT) < 1e-9, f"0 on the line, 0.5 m away {half:.2f}")
    check(abs(far - roadmap.ROUTE_WEIGHT * roadmap.ROUTE_SATURATION_M) < 1e-9, f"2 m away saturated at {far:.2f}")
    prm.set_route_line(None)
    check(prm._route_cost(ids[(4, 4)]) == 0.0, "line removed: no route cost")

    print("== a goal left in the attempt (exclude) ==")
    prm, ids = lattice()
    rules = frontier.FrontierRules(FakeEnv(), prm)
    first = rules.choose((0.0, 0.0), FakeMap(), start_node=ids[(0, 0)])
    check(first is not None, f"a frontier goal ({first.node_xy if first else None})")
    if first is not None:
        again = rules.choose((0.0, 0.0), FakeMap(), start_node=ids[(0, 0)], exclude=[first.node_xy])
        d = None if again is None else float(np.hypot(again.node_xy[0] - first.node_xy[0],
                                                      again.node_xy[1] - first.node_xy[1]))
        check(d is not None and d > frontier.FRONTIER_REFUSED_RADIUS_M,
              f"with it excluded, another goal {d if d is None else round(d, 2)} m away")


def mission():
    print("== the whole fake mission, world A, in cruise, --goals frontier ==")
    import test_e2e_loop as T
    import test_mission as M
    with contextlib.redirect_stdout(io.StringIO()):
        r = M.run(walls=M.WORLDS['A'], name='frontier', cruise=True, extra_args=['--goals', 'frontier'])
    log = r['log']
    seen = [int(v) for v in re.findall(r'area seen (\d+)%', log)]
    goals = len(re.findall(r'\[FRONTIER\] Goal:', log))
    chained = len(re.findall(r'next cell while walking|done while walking', log))
    end = re.search(r'\[FRONTIER\] End of the exploration: ([^,]+)', log)
    track = np.array(T.ROBOT.track, dtype=float).reshape(-1, 2)
    check('Traceback' not in log, "no traceback in the log")
    check('[CONFIG] Goals: frontier' in log, "the option is in the log")
    check(end is not None, f"the exploration ends by itself ({end.group(1) if end else None})")
    check(seen and seen[-1] >= 90, f"area seen at the end {seen[-1] if seen else None}% (at least 90)")
    check(goals >= 10, f"frontier goals {goals}")
    check(chained >= 5, f"goals reached while walking, the next prepared in the planning thread ({chained})")
    check(len(track) > 1 and float(np.sum(np.hypot(*np.diff(track, axis=0).T))) > 10.0, "the robot walked")


def travel_rule():
    print("\n== Cruise or GraphNav: one decision (travel.graphnav_waypoint) ==")

    def choice(length, goal):
        return travel.Choice(length, 1, goal)

    wps = [dict(name='wp_0', x=0.0, y=0.0), dict(name='wp_7', x=9.0, y=0.0), dict(name='wp_98', x=3.0, y=4.0)]
    near = travel.GRAPHNAV_MIN_WAY_M - 0.5
    wp, how = travel.graphnav_waypoint((0.0, 0.0), choice(near, (7.0, 0.0)), wps)
    check(wp is None, f"way of {near:.1f} m: cruise ({how})")
    wp, how = travel.graphnav_waypoint((0.0, 0.0), choice(12.0, (10.0, 0.0)), wps)
    check(wp is not None and wp['name'] == 'wp_7', f"far goal: GraphNav to the waypoint nearest to it ({how})")
    wp, how = travel.graphnav_waypoint((3.05, 4.05), choice(12.0, (3.5, 4.5)), wps)
    check(wp is None, f"robot already at the waypoint nearest to the goal (17:42, wp_98): cruise ({how})")
    wp, how = travel.graphnav_waypoint((8.0, 1.0), choice(12.0, (10.0, 1.0)), wps)
    check(wp is None, f"waypoint no nearer to the goal than the robot: cruise ({how})")
    wp, how = travel.graphnav_waypoint((0.0, 0.0), choice(12.0, (10.0, 0.0)), [])
    check(wp is None, f"no waypoint: cruise ({how})")


def main():
    units()
    travel_rule()
    mission()
    print(f"\n{'ALL OK' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
