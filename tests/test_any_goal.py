#!/usr/bin/env python3
"""
Any node of the graph as the goal: the navigation gets there, or says it cannot, and never
hangs. Independent of how the goals are chosen (serpentine, frontier).

    python3 tests/test_any_goal.py [--goals 6] [--worlds A B rand1 rand2 rand3] [--seed 1]
    (long: a few minutes, on request)

For each world, goals drawn at random among ALL the nodes of the graph in the world's area: in
the open, next to boxes, inside boxes, behind walls. They are given in order by a goal source
(fake_world.GoalList), as in test_cruise: the real attempts and cruise, the fake Spot in real
time (fake_world.goal_scenario). A goal reached is marked done by the attempt, one it cannot
reach refused.

The truth comes from the fake world: a node is reachable if a disk of radius TRUTH_RADIUS_M
(the 0.30 m clearance rule) can slide from the start to it through free space. For every goal:
  - reachable and done                                   -> OK
  - unreachable and not reached (refused, or left)       -> OK (it noticed)
  - unreachable and reached (done, or the robot centre within GOAL_REACHED_TOLERANCE_M of it)
                                                         -> FAIL (it went where it could not
                                                            go: through an obstacle or closer
                                                            than the rule)
  - reachable and not done                               -> listed (a miss: e.g. a goal beside a
                                                            box where the body cannot turn,
                                                            accepted by the user, 25-11)
and over the whole world: no stretch longer than GOAL_TIME_LIMIT_S without a goal done or
refused (a hang), and the closest approach of the robot centre to an obstacle at or above
CLEARANCE_MIN_M.
"""
import argparse
import contextlib
import io
import os
import shutil
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

import numpy as np                                                   # noqa: E402
from scipy.ndimage import distance_transform_edt, label             # noqa: E402

import fake_world as F                                               # noqa: E402
from spot_explorer import config as P                                # noqa: E402

TRUTH_RADIUS_M = 0.30
CLEARANCE_MIN_M = 0.25        # half the body width: never closer (the 0.30 rule is a margin above it)
GOAL_TIME_LIMIT_S = 180.0
GOAL_SPACING_M = 1.5          # the goals this far from each other and from the start (the goal
                              # source marks the goal nearest to the robot within GoalList.NEAR_M)
START = F.START
RANDOM_AREA = (10.0, 8.0)     # width, height (m) of the random worlds
RUN_DIR = tempfile.mkdtemp(prefix="test_any_goal_")
FAILS = []


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


class TimedGoals(F.GoalList):
    """GoalList that also keeps when each goal was done or refused."""

    def __init__(self, points):
        super().__init__(points)
        self.when = []

    def _mark(self, x, y, into):
        n = len(into)
        super()._mark(x, y, into)
        if len(into) > n:
            self.when.append(time.time())


class TimedLog(io.StringIO):
    """The mission log with the seconds since the start at the head of every line: a stuck stretch
    is found in it by its time."""

    def __init__(self):
        super().__init__()
        self.t0, self._bol = time.time(), True

    def write(self, text):
        for part in text.splitlines(keepends=True):
            if self._bol:
                super().write(f"{time.time() - self.t0:8.1f} ")
            super().write(part)
            self._bol = part.endswith('\n')
        return len(text)


def truth_reachable(world, start_xy):
    """Boolean (W, W) map: cells a disk of TRUTH_RADIUS_M reaches from the start. At least the
    radius, as the robot's rule: a goal exactly 0.30 m from a box is reachable (rand1)."""
    free = distance_transform_edt(~world.occ) * F.CS >= TRUTH_RADIUS_M - 1e-6
    lab, _n = label(free, structure=np.ones((3, 3)))
    r, c = int(start_xy[1] / F.CS), int(start_xy[0] / F.CS)
    k = lab[r, c]
    return (lab == k) if k else np.zeros_like(free)


def world(name):
    """The boxes and the area (width, height) of the world name: A, B or rand<seed>."""
    if name.startswith('rand'):
        return F.random_world(int(name[4:]), *RANDOM_AREA), RANDOM_AREA
    return F.WORLDS[name], (F.LENGTH, F.WIDTH)


def draw_goals(prm, size, n, seed):
    """n graph nodes inside the area, at random, GOAL_SPACING_M from each other and from the start."""
    rng = np.random.default_rng(seed)
    nodes = [tuple(map(float, xy)) for xy in prm.nodes.values()
             if 0.3 <= xy[0] <= size[0] - 0.3 and 0.3 <= xy[1] <= size[1] - 0.3]
    goals = []
    for k in rng.permutation(len(nodes)):
        p = nodes[k]
        if all(np.hypot(p[0] - q[0], p[1] - q[1]) >= GOAL_SPACING_M for q in goals + [START[:2]]):
            goals.append(p)
            if len(goals) == n:
                break
    return goals


def one_world(name, n_goals, seed):
    rects, size = world(name)
    env, prm = F.world_graph()
    goals = draw_goals(prm, size, n_goals, seed)
    rules, track = TimedGoals(goals), []
    folder = tempfile.mkdtemp(prefix=f"{name}_", dir=RUN_DIR)
    out = TimedLog()
    t0 = out.t0
    with contextlib.redirect_stdout(out):
        oks, err = F.goal_scenario(rects, START, rules, folder, track, graph=(env, prm))
    t1 = time.time()
    reach = truth_reachable(F.WORLD, START[:2])
    tr = np.array(track, dtype=float).reshape(-1, 4)[:, :2]
    res = []
    for gx, gy in goals:
        r, c = int(gy / F.CS), int(gx / F.CS)
        closest = float(np.min(np.hypot(tr[:, 0] - gx, tr[:, 1] - gy))) if len(tr) else float('inf')
        res.append(dict(xy=(gx, gy), truth=bool(0 <= r < F.W and 0 <= c < F.W and reach[r, c]),
                        done=(gx, gy) in rules.done_pts, refused=(gx, gy) in rules.refused_pts,
                        closest=closest))
    clear = min((float(F.WORLD.od_at(x, y)) for x, y in tr), default=float('inf'))
    marks = [t0] + rules.when + [t1]
    gaps = [b - a for a, b in zip(marks, marks[1:])]
    k = int(np.argmax(gaps))
    longest = gaps[k]
    if longest > GOAL_TIME_LIMIT_S:
        # The log of the world kept (RUN_DIR is removed at the end): the stretch by its times.
        path = os.path.join(tempfile.gettempdir(), f"test_any_goal_stuck_{name}_{time.strftime('%Y%m%d-%H%M%S')}.log")
        with open(path, 'w') as fh:
            fh.write(out.getvalue())
        print(f"  stuck from {marks[k] - t0:.0f} s to {marks[k + 1] - t0:.0f} s "
              f"({'after the last goal settled' if k == len(gaps) - 1 else f'before the {k + 1}th goal settled, in time order'}): "
              f"the log, times in seconds at the head of each line, in {path}")
    print(f"  {t1 - t0:.0f} s, attempts {oks}, done {len(rules.done_pts)}, refused {len(rules.refused_pts)} "
          f"of {len(goals)}")
    return dict(log=out.getvalue(), err=err, goals=res, clear=clear, longest=longest)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--goals', type=int, default=6)
    ap.add_argument('--worlds', nargs='+', default=['A', 'B', 'rand1', 'rand2', 'rand3'])
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    totals = dict(ok_arrived=0, ok_noticed=0, misses=0, wrong=0)
    t_all = time.time()
    for w in a.worlds:
        print(f"\n== world {w}: {a.goals} random goals ==")
        r = one_world(w, a.goals, a.seed)
        check(r['err'] is None, "no exception" + ("" if r['err'] is None else ":\n" + r['err']))
        check('Traceback' not in r['log'], "no traceback in the log")
        check(len(r['goals']) == a.goals, f"{len(r['goals'])} of {a.goals} goals drawn")
        for g in r['goals']:
            tag = f"({g['xy'][0]:.1f}, {g['xy'][1]:.1f})"
            reached = g['done'] or g['closest'] <= P.GOAL_REACHED_TOLERANCE_M
            if g['truth'] and g['done']:
                totals['ok_arrived'] += 1
                print(f"  [OK ] {tag}: reachable, done")
            elif not g['truth'] and not reached:
                totals['ok_noticed'] += 1
                print(f"  [OK ] {tag}: unreachable, {'refused' if g['refused'] else 'left'} "
                      f"(closest {g['closest']:.2f} m)")
            elif not g['truth']:
                totals['wrong'] += 1
                check(False, f"{tag}: unreachable for the body but reached (closest {g['closest']:.2f} m"
                             f"{', done' if g['done'] else ''})")
            else:
                totals['misses'] += 1
                print(f"  [MISS] {tag}: reachable, not done ({'refused' if g['refused'] else 'left'}, "
                      f"closest {g['closest']:.2f} m)")
        check(r['longest'] <= GOAL_TIME_LIMIT_S, f"longest stretch without a goal settled {r['longest']:.0f} s "
                                                 f"(at most {GOAL_TIME_LIMIT_S:.0f})")
        check(r['clear'] >= CLEARANCE_MIN_M, f"closest approach to an obstacle {r['clear']:.3f} m "
                                             f"(at least {CLEARANCE_MIN_M})")
    shutil.rmtree(RUN_DIR, ignore_errors=True)
    n = sum(totals.values())
    print(f"\n{n} goals: {totals['ok_arrived']} reachable and done, {totals['ok_noticed']} unreachable and "
          f"noticed, {totals['misses']} reachable but missed, {totals['wrong']} unreachable but reached.")
    print(f"\n{'ALL OK' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)} ({time.time() - t_all:.0f} s)")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
