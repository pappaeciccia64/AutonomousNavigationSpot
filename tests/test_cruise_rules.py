#!/usr/bin/env python3
"""
The rules of the cruise, without the robot (fast).

    python3 tests/test_cruise_rules.py

A. Where the robot is along the plan (attempt_cruise: `ahead`, the confirmed stretch still
ahead, and `to_go`, the way left to the goal). The path that comes back over itself: a goal chosen while walking, behind the robot. The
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
     measure is right.
B. The change of goal while walking (attempt_cruise.GoalSwitch), case by case.
C. The heading rule (CruisePlanner._turns_within): forward if the rotation is clear,
   otherwise backward.
D. The edge that goes out of the graph when the frontier closes the path (closed_edge).
E. The scan bundles saved in the background (planning_cycle.BundleSaver): the planner never
   waits for Spot or the disk.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

import shutil                                                        # noqa: E402
import tempfile                                                      # noqa: E402
import time                                                          # noqa: E402
from types import SimpleNamespace as NS                              # noqa: E402

import numpy as np                                                   # noqa: E402
from spot_explorer import planar                                    # noqa: E402
from spot_explorer import records                                   # noqa: E402
from spot_explorer.mission import attempt_cruise as AC               # noqa: E402
from spot_explorer.mission import planning_cycle                     # noqa: E402
from spot_explorer.planning import edge_evaluation                   # noqa: E402
from spot_explorer.robot import motion                               # noqa: E402

FAILS = []


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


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


def check_along():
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
    wrong_new = 0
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
    check(wrong_new == 0, f"wrong by more than 5 cm in {wrong_new} cases out of {n}")


def check_goal_switch():
    print("\n== GoalSwitch: the change of goal while walking ==")
    applied = []
    cruise = NS(target_x=8.5, target_y=3.5, _prepare_next_goal=lambda *a, **k: None,
                _apply_switch=lambda sw: applied.append(sw['goal']))
    planner = NS(switch_job=None, switch_info='x')
    sw = AC.GoalSwitch(cruise, planner)
    check(sw.take({'switch': None}) is None and sw.take({'switch': {'kind': 'start', 'id': 1}}) is None,
          "no switch, or the attempt start: nothing to apply")
    sw.ask("seen 90%")
    check(sw.pending and planner.switch_job is not None, "goal done: the next goal asked to the thread")
    check(sw.late(sw.t0 + 1.0) is None, "waiting: in time")
    check(sw.late(sw.t0 + AC.CRUISE_SWITCH_WAIT_S + 0.1) is not None and planner.switch_job is None,
          "waiting: beyond the wait, the hand-off")
    end = sw.apply({'kind': 'end', 'id': 2, 'reason': 'no goal'})
    check(end == ('no goal', False, True) and planner.switch_info is None,
          f"'end': the cruise ends, no goal with a path ({end})")
    check(sw.take({'switch': {'kind': 'end', 'id': 2}}) is None, "a switch already applied is not taken again")
    check(sw.apply({'kind': 'goal', 'id': 3, 'done': None, 'goal': (1.0, 1.0)}) is None
          and applied[-1] == (1.0, 1.0) and sw.report, "path lost: the new goal applied, the cruise goes on")
    sw.ask("0.40 m from the goal")
    end = sw.apply({'kind': 'goal', 'id': 4, 'done': (8.5, 3.5), 'goal': None, 'why': '0.40 m from the goal',
                    'reason': 'far: GraphNav'})
    check(end is not None and end[1] and not sw.pending, f"goal done, the next not in cruise: hand-off ({end})")
    sw.ask("0.40 m from the goal")
    check(sw.apply({'kind': 'goal', 'id': 5, 'done': (8.5, 3.5), 'goal': (9.0, 9.0)}) is None
          and applied[-1] == (9.0, 9.0) and not sw.pending,
          "goal done, the next one prepared: applied, the cruise goes on")


def check_heading_rule():
    print("\n== Heading rule: forward if the rotation is clear, otherwise backward ==")
    cs, ox, oy = 0.05, -4.0, -2.0
    xs = ox + cs * (np.arange(120) + 0.5)
    ys = oy + cs * (np.arange(80) + 0.5)
    X, Y = np.meshgrid(xs, ys)
    free = NS(obstacle_dist=np.full(X.shape, 5.0), origin_x=ox, origin_y=oy, cell_size=cs)
    # Dead-end corridor along x, 0.7 m wide, closed at x = 1.0: Spot cannot turn round in it.
    od = np.where(np.abs(Y) < 0.35, np.minimum(0.35 - np.abs(Y), np.maximum(1.0 - X, 0.0)), 0.0)
    corridor = NS(obstacle_dist=od, origin_x=ox, origin_y=oy, cell_size=cs)
    f = planning_cycle.CruisePlanner._turns_within
    back_out = [(0.3, 0.0), (-1.0, 0.0), (-2.5, 0.0)]          # robot nose to the dead end, path out
    adv, stop, back, _t = f(back_out, [1, 2], 2.8, free, 0.0)
    check(stop is None and back == [False, False], f"open field: turns round and walks forward ({back})")
    adv, stop, back, _t = f(back_out, [1, 2], 2.8, corridor, 0.0)
    check(stop is None and adv == 2.8 and back == [True, True], f"dead end: out backwards, no rotation ({back})")
    adv, stop, back, _t = f([(0.3, 0.0), (0.3, 0.25)], [1], 0.25, corridor, 0.0)
    check(stop == 'start' and adv == 0.0,
          f"node beside the robot in the corridor: 90 deg neither way, the stretch stops ({stop})")
    # Corridor opening into the open at x < -1.5: out backwards, round at the first node outside.
    opening = NS(obstacle_dist=np.where(X < -1.5, 5.0, od), origin_x=ox, origin_y=oy, cell_size=cs)
    adv, stop, back, _t = f([(0.3, 0.0), (-2.5, 0.0), (-2.5, 1.5)], [1, 2], 4.3, opening, 0.0)
    check(stop is None and back == [True, False], f"backwards out of the corridor, forward once it can turn ({back})")


def check_closed_edge():
    print("\n== The path closed by the frontier: which edge goes out of the graph ==")
    poly = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0), (4.0, 0.0)]   # robot, then nodes 10..13
    robot = edge_evaluation.TEMP_NODE
    ids = [robot, 10, 11, 12, 13]

    def f(dist, reason='obstacle'):
        return planning_cycle.closed_edge(poly, ids, {'dist': dist, 'reason': reason, 'path_len': 4.0})
    check(f(0.5) == (robot, 10), f"closed on the stretch the robot is walking: the robot's link ({f(0.5)})")
    check(f(1.5) == (10, 11), f"closed on the second edge: 10->11 ({f(1.5)})")
    check(f(2.5, 'slope') == (11, 12), "closed by slope on the third edge: 11->12")
    check(f(3.5) is None, "closed within the arrival tolerance of the goal: none, it is the arrival")
    check(f(1.5, 'end_of_data') is None and f(4.0, 'end_of_path') is None, "missing data, end of path: none")


def check_bundle_saver():
    print("\n== Bundle saver: the planner never waits for Spot or the disk ==")
    folder = tempfile.mkdtemp(prefix="saver_")

    class SlowGrid:
        def extra_layers(self, names):
            time.sleep(0.2)                       # a slow request to Spot
            return {'intensity': dict(values=np.ones((2, 2), np.float32), origin=np.zeros(2), cell=0.03)}
    saver = planning_cycle.BundleSaver()
    drops0 = records.MISSION_STATS.get('bundle_drops', 0)
    n = planning_cycle.BUNDLE_QUEUE_MAX + 4
    t0 = time.time()
    for k in range(n):
        saver.put(os.path.join(folder, f"b{k:02d}.npz"), SlowGrid(), dict(time=float(k), x=np.arange(3)))
    put_s = time.time() - t0
    check(put_s < 0.1, f"{n} bundles handed over in {put_s * 1000:.0f} ms: the planner does not wait")
    check(saver.drain(10.0), "drain: everything handed over is written")
    files = sorted(os.listdir(folder))
    drops = records.MISSION_STATS.get('bundle_drops', 0) - drops0
    check(drops >= 1 and len(files) + drops == n and files[-1] == f"b{n - 1:02d}.npz",
          f"behind: the oldest dropped ({drops}), the newest written ({len(files)} files)")
    d = np.load(os.path.join(folder, files[-1]))
    check('intensity' in d.files and 'intensity_origin' in d.files and float(d['extra_time']) >= float(d['time'])
          and list(d['x']) == [0, 1, 2], "same arrays, the extra layers and their time added")
    shutil.rmtree(folder, ignore_errors=True)


def main():
    check_along()
    check_goal_switch()
    check_heading_rule()
    check_closed_edge()
    check_bundle_saver()
    print()
    print("FAILED: " + "; ".join(FAILS) if FAILS else "ALL OK")
    sys.exit(1 if FAILS else 0)


if __name__ == '__main__':
    main()
