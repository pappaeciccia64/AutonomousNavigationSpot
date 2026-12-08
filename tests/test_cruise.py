"""
How the robot moves in CRUISE (continuous motion, attempt_cruise.py): the real planning thread
and attempts, the fake robot of fake_world.py walking in REAL time (the planning cycles take
their real time), goals given one after the other by a small goal source (fake_world.GoalList)
as the serpentine does. The only check of the smoothness of the motion: speed, stops, turns
without stopping, path changes while walking.

    python3 tests/test_cruise.py            (long: ~3 minutes, on request)

  1. open field: one cruise, speed, on the line, scan bundles saved;
  2. wall with a 1.2 m gap: the path changes while walking, the wall corner kept at a distance;
  3. a goal inside a box: left while walking, the next goal in the same cruise;
  4. an obstacle right beyond the goal: done within the arrival tolerance, the next goal while
     walking;
  5. three goals around a wall: one cruise for the three, the goals done while walking, the
     robot never still (neither walking nor turning) between them;
  6. goals done because their surroundings are seen (goal_area, GOAL_SEEN_FRACTION);
  7. a box appears in front of the robot (a block): the goals are left for this attempt, not
     refused for the mission.
The rules of the cruise without the robot: test_cruise_rules.py.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

import fake_world as F                                                        # noqa: E402
from spot_explorer import records                                            # noqa: E402
from spot_explorer.mission import attempt_common, attempt_cruise             # noqa: E402
from spot_explorer.perception import geometry                                # noqa: E402

FAILS = []
TRACK = []          # (x, y, t, yaw) of the fake Spot while it walks
RUN_DIR = tempfile.mkdtemp(prefix="test_cruise_")
CLEAR_MIN = geometry.FRONTIER_CLEARANCE_M - 0.01
START = (2.0, 2.0, 0.785)


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def run(name, rects, goals, on_step=None):
    """The goals in order in the world of rects (fake_world.goal_scenario), and what the
    checks read: log, attempts, goal source, closest approach, stats, the track."""
    print(f"\n== {name} ==")
    rules = F.GoalList(goals)
    folder = tempfile.mkdtemp(prefix="cruise_", dir=RUN_DIR)
    out, t0 = io.StringIO(), time.time()
    TRACK.clear()
    with contextlib.redirect_stdout(out):
        oks, err = F.goal_scenario(rects, START, rules, folder, TRACK, on_step=on_step)
    log = out.getvalue()
    tr = np.array(TRACK) if TRACK else np.zeros((0, 4))
    dt = np.maximum(np.diff(tr[:, 2]), 1e-3) if len(tr) > 1 else np.zeros(0)
    v = np.hypot(np.diff(tr[:, 0]), np.diff(tr[:, 1])) / dt if len(tr) > 1 else np.zeros(0)
    w = np.abs(np.arctan2(np.sin(np.diff(tr[:, 3])), np.cos(np.diff(tr[:, 3])))) / dt if len(tr) > 1 else np.zeros(0)
    scans = os.path.join(folder, 'scans')
    st = {k: v_ for k, v_ in records.MISSION_STATS.items() if k.startswith('cruise')}
    res = dict(log=log, err=err, oks=oks, rules=rules, clear=float(F.ROBOT.min_clear), secs=time.time() - t0,
               stats=st, still=(v < 0.05) & (w < 0.05), tr=tr,
               bundles=len([f for f in os.listdir(scans) if 'cruise' in f]) if os.path.isdir(scans) else 0,
               ends=[l.split('End: ')[1].split('. ')[0] for l in log.splitlines() if '[CRUISE] End:' in l])
    print(f"  {res['secs']:.0f} s, attempts {oks}, goals done {len(rules.done_pts)} of {len(goals)}, "
          f"closest approach of the centre {res['clear']:.2f} m, {st.get('cruises', 0)} cruises, ends {res['ends']}")
    check(err is None, "no exception" + ("" if err is None else ":\n" + err))
    check("Traceback" not in log, "no traceback in the log")
    return res


def pauses(r):
    """Durations (s) of the stretches with the robot still (neither walking nor turning), between
    the first and the last move."""
    tr, still = r['tr'], r['still']
    out, k = [], 0
    while k < len(still):
        if still[k]:
            j = k
            while j < len(still) and still[j]:
                j += 1
            out.append(float(tr[j, 2] - tr[k, 2]))
            k = j
        else:
            k += 1
    return [p for p in out[1:-1] if p >= 0.3] if len(out) > 2 else [p for p in out if p >= 0.3]


def block_scenario():
    """7. A box appears 0.85 m ahead of the robot after 1 m (test_e2e_loop S3): the confirmed
    stretch ends at once (a block) towards A, and towards B too, the robot still facing the box.
    A block says where the robot is, not the goal: both reachable, neither refused for the
    mission by the block (user 06-12; before, both were). The fake robot has no body obstacle
    avoidance and ends up against the box (from 1.4 m ahead it goes round with no block), so
    from there no goal is reachable: the attempts fail, a matter of the attempt, not of this rule."""
    from test_e2e_loop import person_steps_in
    goals = [(6.0, 6.0), (8.5, 2.0)]
    r = run("7. a box appears in front of the robot: a block leaves the goal, does not refuse it",
            [], goals, on_step=person_steps_in(START[:2]))
    check("Block:" in r['log'], "a block happened (the box in front of the robot)")
    blocked = [l for l in r['log'].splitlines()
               if "excluded for the rest of the mission: the confirmed stretch ends" in l]
    check(not blocked, f"no goal excluded for the mission by a block ({len(blocked)})")
    check("left for this attempt (not excluded for the mission: a block" in r['log'],
          "the goal left for this attempt only")


def main():
    t_all = time.time()

    r = run("1. open field", [], [(8.5, 3.5)])
    check(r['oks'] == [True], "arrived")
    st = r['stats']
    check(st.get('cruises') == 1, f"one cruise from the start to the goal ({st.get('cruises')})")
    walked, secs = st.get('cruise_m', 0), st.get('cruise_s', 1)
    check(walked / secs > 0.3, f"cruise speed {walked / secs:.2f} m/s (above 0.3)")
    check(r['bundles'] >= 8, f"scan bundles of the cruise saved ({r['bundles']})")
    check(st.get('cruise_max_dev_cm', 99) < 5, f"on the line ({st.get('cruise_max_dev_cm')} cm)")

    r = run("2. wall with a 1.2 m gap: the path changes while walking",
            [(5.0, 5.2, 0.0, 5.0), (5.0, 5.2, 6.2, 12.0)], [(8.5, 3.5)])
    check(r['oks'] == [True], "arrived through the gap")
    check(r['stats'].get('cruise_replans', 0) > 0, f"path changed while walking ({r['stats'].get('cruise_replans')})")
    check(r['clear'] >= CLEAR_MIN, f"centre at least {CLEAR_MIN:.2f} m from the wall corner ({r['clear']:.2f})")

    r = run("3. a goal inside a box: left while walking, the next in the same cruise",
            [(8.25, 8.75, 3.25, 3.75)], [(8.5, 3.5), (8.5, 6.0)])
    check(r['stats'].get('cruise_goals_left', 0) >= 1 and "left while walking" in r['log'],
          f"the goal in the box left while walking ({r['stats'].get('cruise_goals_left', 0)})")
    check(r['rules'].done_pts == [(8.5, 6.0)], f"the next goal reached ({r['rules'].done_pts})")
    check(r['stats'].get('cruises') == 1, f"one cruise for both ({r['stats'].get('cruises')})")
    check(r['clear'] >= CLEAR_MIN, f"centre at least {CLEAR_MIN:.2f} m from the box ({r['clear']:.2f})")

    r = run("4. an obstacle right beyond the goal, then the next goal",
            [(8.7, 9.3, 3.0, 4.0)], [(8.3, 3.5), (8.5, 8.5)])
    check(len(r['rules'].done_pts) == 2, f"both goals done ({r['rules'].done_pts})")
    check(r['stats'].get('cruise_goals_done', 0) >= 1, f"the next goal while walking "
                                                       f"({r['stats'].get('cruise_goals_done', 0)})")
    check(r['clear'] > 0.0, f"never into the obstacle ({r['clear']:.2f})")

    r = run("5. three goals around a wall: one cruise, never still between the goals",
            [(1.0, 5.5, 5.9, 6.1)], [(8.5, 3.5), (3.5, 8.5), (8.5, 8.5)])
    check(len(r['rules'].done_pts) == 3, f"three goals done ({r['rules'].done_pts})")
    check(r['stats'].get('cruise_goals_done', 0) >= 2, f"done while walking, the next prepared in the planning "
                                                       f"thread ({r['stats'].get('cruise_goals_done', 0)})")
    check(r['stats'].get('cruises') == 1, f"one cruise for the three goals ({r['stats'].get('cruises')})")
    mid = pauses(r)
    check(all(p < 1.0 for p in mid), f"never still between the goals: the turns towards the next one inside "
                                     f"the command ({[round(p, 1) for p in mid]} s still)")
    check(r['clear'] >= CLEAR_MIN, f"centre at least {CLEAR_MIN:.2f} m from the wall ({r['clear']:.2f})")

    # The fake sensor sees through the obstacles, so fake_world turns the "seen" rule off; here
    # it is on, on an open field.
    fake_seen = attempt_common.goal_seen_fraction
    attempt_common.goal_seen_fraction = F.REAL_GOAL_SEEN_FRACTION
    try:
        r = run("6. goals done because their surroundings are seen", [], [(8.5, 3.5), (8.5, 8.5)])
    finally:
        attempt_common.goal_seen_fraction = fake_seen
    check(len(r['rules'].done_pts) == 2, f"two goals done ({r['rules'].done_pts})")
    check(r['stats'].get('cruise_goals_done_seen', 0) >= 1 and attempt_cruise.SEEN_WHY in r['log'],
          f"a goal done because its surroundings are seen ({r['stats'].get('cruise_goals_done_seen', 0)})")

    block_scenario()

    shutil.rmtree(RUN_DIR, ignore_errors=True)
    print(f"\n{'ALL OK' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)} ({time.time() - t_all:.0f} s)")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
