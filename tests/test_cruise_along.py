#!/usr/bin/env python3
"""
Where the robot is along the plan of a cruise (attempt_cruise: `ahead`, the confirmed stretch
still ahead, and `to_go`, the way left to the goal), without the robot.

    python3 tests/test_cruise_along.py

The path that comes back over itself: a goal chosen while walking, behind the robot. The
robot walks the edge A -> B, the path goes on to B, turns and comes back over the same edge
(B -> A) to the goal G behind. The robot, a few cm off the line, is near BOTH the first segment
and the one coming back: the measure along the path must take the first (the robot has not
reached B yet), as motion.path_progress does for the planner and the command sent. Its one rule
for a node passed holds here too: within motion.PATH_NODE_PASSED_M of the next point the robot
counts as on it.

  1. on random edges and random robot positions along them: the measure along the path is the
     way walked from the start (not the way to B and back);
  2. what it changes: `to_go` (arrival and hand-off) and `ahead` (the end of the confirmed
     stretch: a block) on the same cases;
  3. on paths that do not come back (random broken lines going on), the robot within 0.5 m of
     the start of the plan (as in the cruise: a plan is a few tenths of a second old): the
     measure is right, as the projection on the nearest segment (the rule used until 05-12).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

import numpy as np                                                   # noqa: E402
from spot_explorer import planar                                    # noqa: E402
from spot_explorer.mission import attempt_cruise as AC               # noqa: E402
from spot_explorer.robot import motion                               # noqa: E402

FAILS = []


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def nearest_segment(polyline, x, y):
    """The rule used until 05-12: projection on the nearest segment."""
    best, best_s, s0 = np.inf, 0.0, 0.0
    for (ax, ay), (bx, by) in zip(polyline, polyline[1:]):
        abx, aby = bx - ax, by - ay
        L2 = abx * abx + aby * aby
        t = float(np.clip(((x - ax) * abx + (y - ay) * aby) / max(L2, 1e-12), 0.0, 1.0))
        d = float(np.hypot(x - ax - t * abx, y - ay - t * aby))
        if d < best:
            best, best_s = d, s0 + t * float(np.sqrt(L2))
        s0 += float(np.sqrt(L2))
    return best_s


def expected(polyline, s, px, py):
    """Where the robot walked s along the polyline counts, by the rule of motion.path_progress:
    s, or the next point if the robot is within PATH_NODE_PASSED_M of it (not the last one)."""
    acc = 0.0
    for k in range(1, len(polyline) - 1):
        acc += float(np.hypot(polyline[k][0] - polyline[k - 1][0], polyline[k][1] - polyline[k - 1][1]))
        if acc >= s:
            near = np.hypot(px - polyline[k][0], py - polyline[k][1]) <= motion.PATH_NODE_PASSED_M
            return acc if near else s
    return s


def main():
    rng = np.random.default_rng(1)
    n, wrong, wrong_ahead, wrong_handoff = 2000, 0, 0, 0
    worst = 0.0
    for _ in range(n):
        ax, ay = rng.uniform(-10, 10, 2)
        yaw = rng.uniform(-np.pi, np.pi)
        L = rng.uniform(0.4, 1.2)                     # edge A -> B
        ux, uy = np.cos(yaw), np.sin(yaw)
        bx, by = ax + L * ux, ay + L * uy
        s0 = rng.uniform(0.05, L - 0.15)              # robot when the plan was made
        rx0, ry0 = ax + s0 * ux, ay + s0 * uy
        back = rng.uniform(0.3, 1.0)                  # goal behind A, along the same line
        gx, gy = ax - back * ux, ay - back * uy
        polyline = [(rx0, ry0), (bx, by), (ax, ay), (gx, gy)]
        # The robot walked a bit since the plan (up to one period at 0.35 m/s) and is a few cm off.
        walk = rng.uniform(0.0, min(0.14, L - s0 - 0.01))
        off = rng.uniform(-0.03, 0.03)
        px, py = rx0 + walk * ux - off * uy, ry0 + walk * uy + off * ux
        along = AC._along(polyline, px, py)
        true = expected(polyline, walk, px, py)       # walked from the start of the plan
        err = abs(along - true)
        worst = max(worst, err)
        if err > motion.PATH_NODE_PASSED_M + 0.01:
            wrong += 1
            total = planar.polyline_length(polyline)
            to_go_true, to_go_got = total - true, total - along
            # Confirmed stretch: up to B (the turn there), as when the rotation at B stops it.
            advance = L - s0
            ahead_true, ahead_got = advance - true, advance - along
            if ahead_true >= AC.CRUISE_MIN_AHEAD_M > ahead_got:
                wrong_ahead += 1
            if to_go_true > AC.CRUISE_HANDOFF_M >= to_go_got:
                wrong_handoff += 1
    print("== the path coming back over the edge being walked (goal behind the robot) ==")
    check(wrong == 0, f"measure along the path wrong by more than the node margin "
                      f"({motion.PATH_NODE_PASSED_M} m: near B the robot counts as on the way back, as for the "
                      f"planner) in {wrong} cases out of {n} (worst {worst:.2f} m)")
    check(wrong_ahead == 0, f"of which a false end of the confirmed stretch (a block): {wrong_ahead}")
    check(wrong_handoff == 0, f"of which a false 'goal within {AC.CRUISE_HANDOFF_M} m': {wrong_handoff}")

    print("== paths that do not come back, the robot near the start of the plan ==")
    wrong_new = wrong_old = 0
    for _ in range(n):
        pts = [tuple(rng.uniform(-5, 5, 2))]
        h = rng.uniform(-np.pi, np.pi)
        for _k in range(int(rng.integers(1, 6))):
            h += rng.uniform(-1.0, 1.0)                     # at most ~57 deg per corner
            d = rng.uniform(0.3, 1.2)
            pts.append((pts[-1][0] + d * np.cos(h), pts[-1][1] + d * np.sin(h)))
        s = rng.uniform(0.0, min(0.5, planar.polyline_length(pts)))
        # the point at s, a few cm off the line
        acc = 0.0
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            seg = float(np.hypot(bx - ax, by - ay))
            if acc + seg >= s:
                t = (s - acc) / seg
                ux, uy = (bx - ax) / seg, (by - ay) / seg
                off = rng.uniform(-0.03, 0.03)
                px, py = ax + t * (bx - ax) - off * uy, ay + t * (by - ay) + off * ux
                break
            acc += seg
        wrong_new += abs(AC._along(pts, px, py) - expected(pts, s, px, py)) > 0.05
        wrong_old += abs(nearest_segment(pts, px, py) - s) > 0.05
    check(wrong_new == 0, f"wrong by more than 5 cm in {wrong_new} cases out of {n} "
                          f"(the nearest segment, against the position itself: {wrong_old})")
    print()
    print("FAILED: " + "; ".join(FAILS) if FAILS else "ALL OK")
    sys.exit(1 if FAILS else 0)


if __name__ == '__main__':
    main()
