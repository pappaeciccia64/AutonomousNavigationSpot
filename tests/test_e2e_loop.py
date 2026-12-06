"""
One attempt of the real code (goal_attempt.GoalAttempt: the robot goes to a goal point, in
cruise) against the fake robot of fake_world.py, in the cases neither simulator makes: a
person stepping in, falls, a rotation that cannot be done, a bug in the planning thread.

    python3 tests/test_e2e_loop.py          (long: ~2-3 minutes, on request)

  S1  open field: the base check (arrived, no block, scans saved with their extra layers);
  S3  a person steps in front of the robot while it walks;
  S6  a fall halfway, the robot gets up: the fall point occupied, then a second attempt;
  S7  a fall the robot does not get up from: the mission stops, no move from the ground;
  S11 0.80 m corridor, the goal behind the robot (case of 08-10 16:35): the attempt ends,
      the body never in the walls;
  S19 a bug in the planning thread while walking: it comes out of the attempt with its origin,
      the robot is stopped, no hang.
The graph: random nodes (poisson) as in the mission, over the 12 x 12 m world.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
import time
import traceback
from types import SimpleNamespace as NS

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

import fake_world as F                                                        # noqa: E402
from spot_explorer import config as P                                        # noqa: E402
from spot_explorer import records                                            # noqa: E402
from spot_explorer.mission import area, attempt_cruise, goal_attempt, planning_cycle  # noqa: E402
from spot_explorer.perception import low_obstacles                           # noqa: E402
from spot_explorer.planning import mission_graph, roadmap, safe_frontier     # noqa: E402
from spot_explorer.robot import motion                                       # noqa: E402

FAILS = []


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def graph(density, seed):
    """The mission graph over the world (area frame = world frame) and its PRM, no edges yet."""
    env = area.MissionArea(0.3, F.W * F.CS - 0.3, 0.3, F.W * F.CS - 0.3)
    env.set_origin(0.0, 0.0, 0.0)
    mg = mission_graph.build_mission_graph(env, verbose=False, distribution='poisson',
                                           density_per_m2=density, seed=seed)
    prm = roadmap.PRM(min_edge_length=P.PRM_MIN_EDGE_M, max_edge_length=mg.reach_m,
                      connection_radius=P.PRM_CONNECTION_RADIUS_M)
    prm.mission_graph = mg
    mg.into_prm(prm)
    return env, prm


class OneGoal:
    """The goal source of a single attempt: no next goal (the mission always has one, serpentine
    or frontier: here the attempt ends at its goal, or fails)."""
    def done(self, x, y): pass
    def refuse(self, x, y): pass
    def choose(self, robot_xy, global_map, exclude=(), start_node=None): return None


def person_steps_in(start):
    """on_step of S3: once the robot has walked 1 m, a 0.4 m box appears 0.85 m ahead of its
    centre along the direction of travel (beyond half the body, 0.55, plus the margin, 0.10)."""
    state = {}

    def on_step(x, y):
        prev, state['prev'] = state.get('prev'), (x, y)
        if state.get('done') or prev is None or np.hypot(x - prev[0], y - prev[1]) < 1e-3:
            return
        if np.hypot(x - start[0], y - start[1]) < 1.0:
            return
        state['done'] = True
        d = np.hypot(x - prev[0], y - prev[1])
        cx, cy = x + 0.85 * (x - prev[0]) / d, y + 0.85 * (y - prev[1]) / d
        F.WORLD.dynamic = (cx - 0.2, cx + 0.2, cy - 0.2, cy + 0.2)
        F.WORLD._recompute()
    return on_step


def falls_halfway(start, goal):
    """on_step of S6/S7: the robot falls once it is halfway to the goal."""
    half = 0.5 * float(np.hypot(goal[0] - start[0], goal[1] - start[1]))

    def on_step(x, y):
        if F.FALL['armed'] and np.hypot(x - start[0], y - start[1]) >= half:
            F.FALL.update(armed=False, fallen=True, where=(x, y))
    return on_step


def run(name, rects, start, goal, person=False, fall=None, second_attempt=False, density=5.0, seed=1):
    """One attempt towards goal (a second one with second_attempt) in the world rects, the robot
    at start = (x, y, yaw). fall: 'recoverable' / 'unrecoverable' halfway."""
    F.WORLD, F.ROBOT = F.World(rects), F.Robot(*start)
    # The obstacle filters are aligned to the world and survive from one scan to the next:
    # every scenario is a new world with the same coordinates.
    safe_frontier.OBSTACLE_HISTORY.reset()
    low_obstacles.HISTORY.reset()
    F.FALL.update(armed=fall is not None, fallen=False, recoverable=(fall == 'recoverable'), where=None)
    records.MISSION_STATS['falls'] = records.MISSION_STATS['self_rights'] = 0
    for k in list(records.MISSION_STATS):
        if k.startswith('cruise'):
            del records.MISSION_STATS[k]
    for k in list(records.MISSION_STATS['time_s']):
        records.MISSION_STATS['time_s'][k] = 0.0
    steps = [f for f in (person_steps_in(start) if person else None,
                         falls_halfway(start, goal) if fall else None) if f is not None]
    env, prm = graph(density, seed)
    env.state.goal_rules = OneGoal()
    folder = tempfile.mkdtemp(prefix="mission_e2e_")
    gg = NS(global_occupancy_map=None, global_terrain_map=None)
    spot = F.RTSpot((lambda x, y: [f(x, y) for f in steps]) if steps else None)
    tracker = F.PlanTracker()
    out = io.StringIO()
    err, ok, ok2 = None, None, None
    t0 = time.time()

    def attempt(k):
        return goal_attempt.GoalAttempt(F.FakeLocalGrid(), gg, spot, spot, env, goal, prm,
                                        mission_folder=folder, iteration=k,
                                        verification_tracker=tracker).run()
    with contextlib.redirect_stdout(out):
        try:
            ok = attempt(0)
            if second_attempt:
                ok2 = attempt(1)
            attempt_cruise.stop_if_moving(env, "end of the scenario")
        except motion.RobotFallenError as e:
            ok = f"RobotFallenError: {e}"
        except Exception:
            err = traceback.format_exc()
    tracker.stop()
    planning_cycle.BUNDLE_SAVER.drain()                  # the bundles of the cruise
    records.VIS_EXECUTOR.submit(lambda: None).result()   # wait for the saves
    ok = bool(ok) if isinstance(ok, np.bool_) else ok
    ok2 = bool(ok2) if isinstance(ok2, np.bool_) else ok2
    log = out.getvalue()
    scans = os.path.join(folder, "scans")
    n_scans = len(os.listdir(scans)) if os.path.isdir(scans) else 0
    tr = np.array(F.ROBOT.track, dtype=float).reshape(-1, 2)
    walked = float(np.sum(np.hypot(*np.diff(tr, axis=0).T))) if len(tr) > 1 else 0.0
    ends = [l.split('End: ')[1].split('. ')[0] for l in log.splitlines() if '[CRUISE] End:' in l]
    print(f"\n{name}  ({time.time() - t0:.1f} s)")
    if err:
        print(err)
    print(f"       outcome {ok}" + (f" / {ok2}" if second_attempt else "") + f", {walked:.1f} m, "
          f"closest approach of the centre to an obstacle {F.ROBOT.min_clear:.2f} m, scans {n_scans}, "
          f"cruise ends {ends}")
    return dict(ok=ok, ok2=ok2, err=err, log=log, scans=n_scans, folder=folder, ends=ends,
                min_clear=F.ROBOT.min_clear, final=(F.ROBOT.x, F.ROBOT.y), gg=gg, walked=walked,
                seconds=time.time() - t0)


def main():
    print("Fake robot, real code, one attempt in cruise towards a goal point.")
    goal = (8.5, 3.5)

    r = run("S1. open field, ghost cells in the corners of every window", [], (2.0, 2.0, 0.785), goal)
    check(r['err'] is None, "no exception")
    d = float(np.hypot(r['final'][0] - goal[0], r['final'][1] - goal[1]))
    check(r['ok'] is True and d <= P.GOAL_REACHED_TOLERANCE_M + 0.05,
          f"arrived, {d:.2f} m from the goal (tolerance {P.GOAL_REACHED_TOLERANCE_M:.2f})")
    check('[CRUISE] Block:' not in r['log'] and '[RETREAT]' not in r['log'],
          "no block and no retreat on free terrain")
    check("[CRUISE] Plan" in r['log'], "[CRUISE] Plan lines present")
    check(r['scans'] > 0, f"{r['scans']} scan bundles saved")
    if r['scans']:
        scans = os.path.join(r['folder'], 'scans')
        b = np.load(os.path.join(scans, sorted(os.listdir(scans))[0]))
        check('intensity' in b.files and b['intensity'].shape == (F.N, F.N) and 'intensity_origin' in b.files
              and 'no_step' not in b.files,
              "extra layers in the bundle: intensity saved with its origin, no_step absent without harm")

    # A person steps in 0.85 m ahead of the centre (0.3 m from the nose): the obstacle filter
    # counts it from its second scan, ~0.6 s, so the cruise stops late. On the robot the brake is
    # Spot's own body obstacle avoidance, on in every command; this fake robot does not model it.
    # So (user, 26-11): the centre never inside the obstacle and the attempt ends cleanly.
    r = run("S3. a person steps in front of the robot while it walks", [], (2.0, 2.0, 0.785), goal, person=True)
    check(r['err'] is None, "no exception")
    check(r['min_clear'] > 0.0, f"the centre never inside the obstacle that appeared ({r['min_clear']:.2f} m; "
                                f"the body is Spot's obstacle avoidance)")
    check(r['ok'] is not None, f"the attempt ends cleanly ({r['ok']}, ends {r['ends']})")

    r = run("S6. fall halfway, the robot gets up; then a second attempt", [], (2.0, 2.0, 0.785), goal,
            fall='recoverable', second_attempt=True)
    check(r['err'] is None, "no exception")
    check(F.FALL['where'] is not None and records.MISSION_STATS['self_rights'] == 1,
          "fall detected and robot up again")
    if F.FALL['where'] is not None:
        fx, fy = F.FALL['where']
        gm = r['gg'].global_occupancy_map
        check(gm is not None and gm.is_occupied(fx, fy), f"fall point ({fx:.2f}, {fy:.2f}) occupied in the global map")
    check(r['ok'] is False, f"the first attempt fails ({r['ok']})")
    check(r['ok2'] is not None, f"second attempt made ({r['ok2']})")

    r = run("S7. fall the robot does NOT get up from", [], (2.0, 2.0, 0.785), goal, fall='unrecoverable')
    check(r['err'] is None and isinstance(r['ok'], str) and r['ok'].startswith("RobotFallenError"),
          "the mission stops with RobotFallenError (main() catches it and calls the operator)")
    check("[RETREAT]" not in r['log'], "no attempt to move from the ground")

    # Mission 08-10 16:35: narrow corridor and the goal BEHIND the robot, a ~180 degree rotation
    # where it cannot turn. The cruise walks backwards (CruisePlanner._turns_within) or the goal
    # fails: either way the attempt ends and the body never enters the walls. 16 nodes/m2, so
    # that the 0.20 m band where the centre may stand has nodes.
    r = run("S11. 0.80 m corridor, goal behind: rotation impossible (case 16:35)",
            [(0.0, 12.0, 0.0, 3.10), (0.0, 12.0, 3.90, 12.0)], (7.0, 3.5, 0.0), (3.5, 3.5), density=16.0)
    check(r['err'] is None, "no exception")
    check(r['ok'] is not None, f"the attempt ends ({r['ok']}, ends {r['ends']})")
    check(r['min_clear'] > 0.0, f"never enters the walls (closest approach {r['min_clear']:.2f} m)")
    print(f"       walked {r['walked']:.1f} m" + (" backwards" if '| backward' in r['log'] or 'tail first' in r['log'] else ""))

    # S19: a bug in the planning cycle while the robot walks (user, 25-11: bugs in the decisions
    # are not hidden). The planning thread keeps it and stops planning; the cruise raises it
    # within one turn, stops the robot, and the bug goes up to the caller (mission/run.py: the
    # emergency procedure, test_mission).
    real_call = planning_cycle.CruisePlanner.__call__

    def buggy_call(self):
        if np.hypot(F.ROBOT.x - 2.0, F.ROBOT.y - 2.0) > 1.0:
            raise TypeError("injected bug in the planning cycle")
        return real_call(self)
    planning_cycle.CruisePlanner.__call__ = buggy_call
    try:
        r = run("S19. bug in the planning cycle while walking", [], (2.0, 2.0, 0.785), goal)
    finally:
        planning_cycle.CruisePlanner.__call__ = real_call
    check(r['err'] is not None and "TypeError: injected bug in the planning cycle [raised in the "
          "planning thread]" in r['err'], "the bug comes out of the attempt, with its type and origin")
    check("buggy_call" in (r['err'] or ""), "the planning thread's traceback is in the message")
    check(r['log'].count("[PLANNING] Bug in the planning cycle") == 1, "the bug is printed once")
    check("[STOP] Move interrupted" in r['log'], "the robot is stopped")
    moved = float(np.hypot(r['final'][0] - 2.0, r['final'][1] - 2.0))
    check(moved < 2.0, f"stopped soon after the bug ({moved:.2f} m from the start)")
    check(r['seconds'] < 60.0, f"no hang ({r['seconds']:.0f} s)")

    for d in [x for x in os.listdir(tempfile.gettempdir()) if x.startswith("mission_e2e_")]:
        shutil.rmtree(os.path.join(tempfile.gettempdir(), d), ignore_errors=True)
    print("\n" + "=" * 70)
    print("ALL OK" if not FAILS else f"{len(FAILS)} CHECKS FAILED:\n  - " + "\n  - ".join(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
