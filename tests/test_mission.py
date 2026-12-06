"""
WHOLE MISSION test: the real run.main(), from start-up to the final sit, against the fake robot
and the fake GraphNav of fake_world.py, in the cases neither simulator makes.

    python3 tests/test_mission.py           (long: ~15 minutes, on request)

The area is 9 x 9 m, the robot starts 1.5 m inside its back and right borders, the goals are the
serpentine's (the default).
  A  a wall, a room closed on every side, a box; a fiducial (ID 7) 1 m behind the start: the
     mission explores by itself, goes with GraphNav where the way is long, comes back to wp_0
     and measures the drift on the tag;
  B  the longer wall and one more obstacle, no fiducial: started and closed without it;
  C  world B with forced failures: attempts failed on purpose, a fall after a GraphNav trip,
     the return to wp_0 stuck 0.60 m from the start (the robot sits down there);
  D  world A with the battery dropping one point per reading from 36%: below 30% the mission
     stops exploring and closes as at the end (return to wp_0);
  E  the start closed all around (28-10 14:17, tall grass): the mission ends in order;
  G  the return to wp_0 "arrived" but 0.8 m to the side (29-10 10:57): corrected on the tag;
  F  emergencies: an exception, Ctrl+C, a bug in the planning thread: the robot sits, the
     motors go off, the GraphNav map is downloaded, the error goes on, no hang.
"""
import contextlib
import glob
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

import fake_world as F                                                        # noqa: E402
from spot_explorer import config                                             # noqa: E402
from spot_explorer.mission import goal_attempt, planning_cycle               # noqa: E402
from spot_explorer.robot import battery, motion                              # noqa: E402

FAILS = []
TAG_A = (7, F.START[0] - 1.0, F.START[1])          # 1 m behind the start (the rear camera sees it)


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def end_of_exploration(log):
    """(goals done, area seen %) of the [PROGRESS] End line, or (None, None)."""
    m = re.search(r'\[PROGRESS\] End of exploration: goals done (\d+) \| area seen (\d+)%', log)
    return (int(m.group(1)), int(m.group(2))) if m else (None, None)


def check_common(r, return_ok=True):
    log = r['log']
    print(f"  ({r['seconds']:.0f} s)")
    check(r['ok'] is True, "main() gets to the end without exceptions")
    check('Traceback' not in log and 'Traceback' not in r['out'], "no exception in the log")
    if return_ok:
        check("return to wp_0: arrived" in log, "return to wp_0 successful")
    check("[FINAL SCAN] Done" in log, "final scan done")
    check("[ANCHORING]" in log, "final anchoring called")


def world_a_or_b(name, r):
    """The mission explores by itself, in cruise, and the fiducial (A) or its absence (B)."""
    log = r['log']
    goals, seen = end_of_exploration(log)
    # B: the part beyond the long wall is reached only through a 0.6 m passage, too narrow for
    # the 0.30 m margin from the centre: the mission ends with what it can reach.
    least = 95 if name == 'A' else 80
    check(seen is not None and seen >= least and "[SERPENTINE] End of the exploration" in log,
          f"the exploration ends by itself, area seen {seen}% (at least {least})")
    check(goals is not None and goals >= 8, f"goals done: {goals}")
    check("[CRUISE] Start" in log and "done while walking" in log,
          "in cruise, goals done while walking with the next one prepared in the planning thread")
    check("[BATTERY] Charge not available" in log and "[BATTERY] RETURN" not in log,
          "without the charge in the robot state the mission goes on without a return")
    check(len(r['gn'].trips) >= 2, f"GraphNav trips (to a far goal, return to wp_0): {len(r['gn'].trips)}")
    if name == 'A':
        check("arrival facing" in log and len(r['gn'].headings) > 0,
              f"a GraphNav trip to a goal arrives turned towards it ({len(r['gn'].headings)})")
        check(len(r['gn'].headings) < len(r['gn'].trips), "the return to wp_0 keeps the waypoint heading")
        check("[FIDUCIAL] Starting fiducial: tag 7 at 1.00 m, behind" in log,
              "starting fiducial seen behind the robot, any ID")
        check("[FIDUCIAL INIT] Fiducial searched: ID 7" in log and "[FIDUCIAL INIT] ✓" in log,
              "localization on the fiducial found, after wp_0")
        check("[WP0] According to the tag the robot is 0.00 m from the starting point" in log
              and "[WP0] CORRECTION" not in log, "right return to wp_0: no correction")
        check("I see again tag 7" in log and "it moved by 0.00 m" in log,
              "back on wp_0 the tag is seen again and the drift is measured")
    else:
        check("[FIDUCIAL] No fiducial" in log and "[FIDUCIAL INIT]" not in log,
              "without a fiducial it starts without, and without trying the localization")


@contextlib.contextmanager
def forced_failures():
    """The 3rd and 5th attempt fail without moving the robot (not the 1st: it is the first
    scan, without it there is no map); the first check after a GraphNav trip to a goal finds
    the robot fallen (fake: it is already standing)."""
    real_run, real_fall = goal_attempt.GoalAttempt.run, motion.check_and_recover_fall
    n = {'attempts': 0, 'trips': 0}

    def run(self):
        n['attempts'] += 1
        if n['attempts'] in (3, 5):
            print(f"[FAKE] attempt {n['attempts']} failed on purpose")
            self.env.state.attempt_fail_why = "failed on purpose (test)"
            return False
        return real_run(self)

    def fall(rsc, cc, gm, where, *a, **k):
        if where == "during the move with GraphNav":
            n['trips'] += 1
            if n['trips'] == 1:
                print("[FAKE] fall during the GraphNav move")
                return 'fallen'
        return real_fall(rsc, cc, gm, where, *a, **k)

    goal_attempt.GoalAttempt.run, motion.check_and_recover_fall = run, fall
    try:
        yield n
    finally:
        goal_attempt.GoalAttempt.run, motion.check_and_recover_fall = real_run, real_fall


def world_c(r, n):
    log = r['log']
    forced = log.count("[FAKE] attempt")
    check(forced == 2, f"forced failures: {forced} of 2 ({n['attempts']} attempts)")
    check(log.count("not reached (failed on purpose (test))") == forced,
          "each failed goal refused for the rest of the mission, with its reason")
    check("[FALL] Got up after the move with GraphNav" in log, "fall after a GraphNav trip: the robot gets up")
    goals, seen = end_of_exploration(log)
    check(seen is not None, f"the exploration still ends, area seen {seen}%")
    check(log.count("Goal: point") < 80, "no endless loop of choices")
    check("return to wp_0: arrived" not in log
          and "Return to wp_0 NOT successful but near: stopped 0.60 m from wp_0 (reason: blocked (STUCK)" in log,
          "return to wp_0 stopped at 0.60 m: NOT successful, but near")
    check("[DRIFT] return to wp_0 (stopped nearby)" in log, "drift measured even when stopped near wp_0")
    check("Return to wp_0 failed: the robot sits down" in log, "the robot sits down where it is")


@contextlib.contextmanager
def falling_battery(from_pct=36.0, points_per_read=1.0):
    """Every reading one point less, from from_pct (one reading per loop turn)."""
    real_read, real_s = battery.read_battery, config.BATTERY_SAMPLE_S
    n = {'reads': 0}

    def read(rsc):
        n['reads'] += 1
        return {'charge_pct': max(0.0, from_pct - points_per_read * (n['reads'] - 1)),
                'spot_runtime_min': 40.0}

    battery.read_battery, config.BATTERY_SAMPLE_S = read, 0.0
    try:
        yield n
    finally:
        battery.read_battery, config.BATTERY_SAMPLE_S = real_read, real_s


def world_d(r):
    log = r['log']
    goals, seen = end_of_exploration(log)
    check("[BATTERY] RETURN: charge 29% <= threshold 30% (2 readings in a row)" in log,
          "the return triggers at the second reading below 30%")
    check("[BATTERY] Mission closed before finishing the exploration" in log and seen is not None and seen < 90,
          f"exploration stopped before the end (area seen {seen}%)")
    check("EARLY RETURN" in log, "the summary says the mission returned because of the battery")
    csvs = glob.glob(os.path.join(r['root'], "MissionLogs", "*", "battery.csv"))
    check(bool(csvs) and len(open(csvs[0]).read().splitlines()) > 5, "battery.csv written")
    js = glob.glob(os.path.join(r['root'], "MissionLogs", "*", "mission_summary.json"))
    st = json.load(open(js[0]))['mission_stats'] if js else {}
    check(st.get('battery_return') is True, "mission_summary.json: battery_return")


def emergencies():
    """Mission interrupted halfway (exception or Ctrl+C at the second attempt, a bug in the
    planning thread while walking): the robot sits, the motors power off and the GraphNav map
    is downloaded, then the error goes on."""
    for how, err in (("exception", RuntimeError("fake failure")), ("Ctrl+C", KeyboardInterrupt())):
        print(f"\nWorld F: interrupted by {how} at the second attempt.")
        real = goal_attempt.GoalAttempt.run
        n = {'k': 0}

        def run(self, _err=err):
            n['k'] += 1
            if n['k'] == 2:
                raise _err
            return real(self)
        goal_attempt.GoalAttempt.run = run
        try:
            try:
                r = F.run_mission(name=f"MISSION_F_{'exception' if how == 'exception' else 'ctrlc'}")
                rise = r['ok'] is False
            except KeyboardInterrupt:
                rise, r = True, None
        finally:
            goal_attempt.GoalAttempt.run = real
        if r is None:      # Ctrl+C: the log is in the mission folder
            logs = sorted(glob.glob(os.path.join(F.RUN_DIR, "fake_mission_*", "MissionLogs",
                                                 "*", "mission_log.txt")), key=os.path.getmtime)
            log = open(logs[-1]).read() if logs else ""
        else:
            log = r['log']
        check(rise, f"{how}: the mission ends with the error")
        check("[EMERGENCY] Robot sitting and motors off." in log, f"{how}: robot sitting and motors off")
        check("[EMERGENCY] GraphNav map downloaded." in log, f"{how}: GraphNav map downloaded")

    print("\nWorld F: a bug in the planning cycle during the cruise.")
    real_call = planning_cycle.CruisePlanner.__call__
    n = {'k': 0}

    def buggy_call(self):
        n['k'] += 1
        if n['k'] == 40:
            raise TypeError("injected bug in the planning cycle")
        return real_call(self)
    planning_cycle.CruisePlanner.__call__ = buggy_call
    try:
        r = F.run_mission(name="MISSION_F_planning_bug")
    finally:
        planning_cycle.CruisePlanner.__call__ = real_call
    log = r['log']
    check(n['k'] >= 40, f"the bug fired in the planning thread ({n['k']} cycles)")
    check(r['ok'] is False, "planning bug: the mission ends with the error")
    check("injected bug in the planning cycle [raised in the planning thread]" in log + r['out'],
          "planning bug: raised by the main thread, with its origin")
    check("[EMERGENCY] Robot sitting and motors off." in log, "planning bug: robot sitting and motors off")
    check("[EMERGENCY] GraphNav map downloaded." in log, "planning bug: GraphNav map downloaded")
    check(r['seconds'] < 300, f"planning bug: no hang ({r['seconds']:.0f} s)")


def main():
    for name, tag in (('A', TAG_A), ('B', None)):
        print(f"\nWorld {name}: a whole mission{' with a fiducial behind the start' if tag else ''}.")
        r = F.run_mission(F.WORLDS[name], f"MISSION_{name}", fiducial=tag)
        check_common(r)
        world_a_or_b(name, r)

    print("\nWorld C: B with forced failures, the return to wp_0 stuck at 0.60 m.")
    with forced_failures() as n:
        r = F.run_mission(F.WORLDS['B'], "MISSION_C", stuck_wp0_m=0.6)
    check_common(r, return_ok=False)
    world_c(r, n)

    print("\nWorld D: A with the battery running down.")
    with falling_battery():
        r = F.run_mission(F.WORLDS['A'], "MISSION_D")
    check_common(r)
    world_d(r)

    print("\nWorld E: the start closed all around (28-10 14:17, tall grass).")
    enclosed = [(0.4, 2.6, 0.4, 0.6), (0.4, 2.6, 2.4, 2.6), (0.4, 0.6, 0.4, 2.6), (2.4, 2.6, 0.4, 2.6)]
    r = F.run_mission(enclosed, "MISSION_E")
    check_common(r)
    check("End of the exploration: no point left with something to see that the robot can reach" in r['log'],
          "the end says nothing else can be reached")

    print("\nWorld G: the return to wp_0 'arrived' but 0.8 m to the side (29-10 10:57: 1.2 m).")
    r = F.run_mission(F.WORLDS['A'], "MISSION_G", fiducial=TAG_A, wp0_offset_m=0.8)
    check_common(r)
    log = r['log']
    check("[WP0] According to the tag the robot is 0.80 m from the starting point" in log,
          "the tag measures the true offset from the start (0.80 m)")
    check("[WP0] CORRECTION 1/2" in log and "[WP0] After correction 1: 0.00 m from the start (before 0.80 m)" in log
          and "CORRECTION 2/2" not in log, "relocalization on the tag: one correction is enough")

    emergencies()

    print("\n" + "=" * 70)
    print("ALL OK" if not FAILS else f"{len(FAILS)} CHECKS FAILED:\n  - " + "\n  - ".join(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
