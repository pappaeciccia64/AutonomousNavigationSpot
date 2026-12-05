#!/usr/bin/env python3
"""
How the robot travels towards a goal, whatever chose it (serpentine or frontier), without the
robot.

    python3 tests/test_travel.py

  1. the route of the visit as a cost in the path search (PRM.set_route_line): zero on the
     line, growing with the distance, saturated; none without a line;
  2. cruise or GraphNav (travel.graphnav_waypoint): a short way in cruise, a far goal with
     GraphNav to the waypoint nearest to it, unless the robot is already there or no waypoint
     is nearer to the goal than the robot.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

from spot_explorer.mission import travel                             # noqa: E402
from spot_explorer.planning import roadmap                           # noqa: E402
from test_frontier import lattice                                    # noqa: E402

FAILS = []


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def route_line():
    print("== the route of the visit as a cost ==")
    prm, ids = lattice()
    check(prm._route_cost(ids[(4, 4)]) == 0.0, "no line: no route cost")
    prm.set_route_line([(0.0, 0.0), (4.0, 0.0)])
    on, half, far = prm._route_cost(ids[(4, 0)]), prm._route_cost(ids[(4, 1)]), prm._route_cost(ids[(4, 4)])
    check(on == 0.0 and abs(half - 0.5 * roadmap.ROUTE_WEIGHT) < 1e-9, f"0 on the line, 0.5 m away {half:.2f}")
    check(abs(far - roadmap.ROUTE_WEIGHT * roadmap.ROUTE_SATURATION_M) < 1e-9, f"2 m away saturated at {far:.2f}")
    prm.set_route_line(None)
    check(prm._route_cost(ids[(4, 4)]) == 0.0, "line removed: no route cost")


def cruise_or_graphnav():
    print("== cruise or GraphNav: one decision (travel.graphnav_waypoint) ==")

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
    route_line()
    cruise_or_graphnav()
    print(f"\n{'ALL OK' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
