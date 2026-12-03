"""
The cruise of CellAttempt (see cell_attempt.py), the only way the robot moves in a cell attempt:
the robot walks along the path without stopping at the nodes, while the frontier thread runs
the whole planning cycle (planning_cycle.CruisePlanner) and the main thread sends it the
stretch confirmed free of every new plan (motion.PathCommand).

    attempt start --> the first cycle of the planning thread (_start_in_thread: seen check,
        local data into the graph, goal and path), its first plan the first command
        (_first_plan); then _cruise():
        thread: scan, maps, edges, Dijkstra, frontier every PLAN_PERIOD_S (planning_cycle.plan_period)
        main:   at every new plan, send its confirmed stretch (it replaces the previous
                one without stopping the robot); the robot never goes beyond the stretch
                confirmed by the last plan
    the cruise ends when: arrived at the goal; the next cell cannot be prepared in cruise
        (the hand-off); no goal with a path in the cell and no other cell; blocked on the spot
        (BLOCK_STILL_MAX blocks without moving); the command ends badly (stopped, off the
        path); no new plan for plan_stale_s(); fall (checked every CRUISE_FALL_CHECK_S);
        low battery; no progress towards the goal for CRUISE_NO_PROGRESS_S (a failure of the
        goal, no new cruise). After an exception the attempt starts a new cruise from where the
        robot is (cell_attempt.MAX_CRUISE_RESTARTS, in a row without progress).

While the thread plans the main thread does not touch graph and maps: it sends commands,
reads plans and the robot state. It takes them back after stop_planning().

Without stopping, while the robot walks on the last stretch confirmed (the command lasts
PATH_HOLD_S, so the main thread has that long):
  - no way on (goal isolated, plan 'no_path'; or the confirmed stretch ends ahead of the
    robot: a block at once, _block_goal): the planning thread itself chooses another goal in
    the cell, or the next cell (_on_no_path); with none the cruise ends;
  - the cell done (seen CELL_SEEN_FRACTION, or the goal within CRUISE_HANDOFF_M): the planning
    thread prepares the next cell and the same cruise goes on (_prepare_next_cell);
  - the next cell not prepared in cruise (far: GraphNav; none): the hand-off. Inside the
    target cell and within CRUISE_HANDOFF_M of the goal (or within
    GOAL_REACHED_TOLERANCE_M with the last stretch closed by an obstacle), the attempt
    ends successfully with the robot still walking towards the goal (env._moving_pc, last
    command over the whole confirmed stretch, not PATH_HOLD_S): the
    mission marks the cell and the next attempt starts while the robot walks; its first plan
    carries the rotation at the start (forward or backward), made on the spot inside the new
    command. An attempt that fails before its first command (no valid goal, cell not
    reachable in the graph: only computations) leaves the robot walking, and the mission goes
    on to the next cell. stop_if_moving stops it before GraphNav and at the end of the
    exploration.
"""
import functools
import re
import threading
import time

import numpy as np

from spot_explorer import config as P
from spot_explorer.graphnav import map_recording
from spot_explorer.mission.cells import POINT_GOAL_MODES
from spot_explorer.mission import planning_cycle
from spot_explorer.mission import mission_prm
from spot_explorer.planning import goal as goal_choice
from spot_explorer.mission import attempt_common
from spot_explorer.mission import travel
from spot_explorer.mission.attempt_common import CONTINUE, STOP, FAILED, battery_return_due
from spot_explorer.perception import gait
from spot_explorer.perception import global_maps
from spot_explorer.perception import geometry
from spot_explorer.planning import roadmap
from spot_explorer.planning import edge_evaluation
from spot_explorer.records import HANDOFF, MISSION_STATS, BodyTiltRecorder, append_trajectory, timing_add
from spot_explorer.robot import connection
from spot_explorer.robot import motion
from spot_explorer.robot import photos
from spot_explorer.robot.errors import ROBOT_ERRORS, describe, optional

CRUISE_POLL_S = 0.2             # main thread: one feedback reading every 0.2 s
# No new plan for this many planning periods (planning_cycle.plan_period): stop. The commands
# sent last at least that long (plus a feedback reading), and never less than motion.PATH_HOLD_S:
# with a longer period the robot would otherwise stop by the end of its own command (the dead man)
# before a late plan arrives. At the 0.4 s period: 1.2 s and 2.0 s, as before.
PLAN_STALE_PERIODS = 3
CRUISE_MIN_AHEAD_M = 0.10       # confirmed stretch ahead of the robot below this: stop
CRUISE_BAD_PLANS = 3            # consecutive plans without scan or with an error: stop
# Blocks with the robot still (moved less than BLOCK_STILL_M since the previous one): after
# BLOCK_STILL_MAX of them the next goal is not asked for, the robot is blocked on the spot (every
# goal needs a way it cannot take from here) and the attempt ends, a failure of the cell.
BLOCK_STILL_M = 0.30
BLOCK_STILL_MAX = 3
BLOCKED_ON_SPOT = "blocked on the spot"
# Progress: the robot gets CRUISE_PROGRESS_M closer (straight line) to the goal than it has been
# so far; a new goal starts its own count. No progress for CRUISE_NO_PROGRESS_S ends the cruise
# and the attempt, a failure of the goal (the frontier refuses it). It replaces a limit on the
# whole cruise (CRUISE_MAX_S, 180 s), which a cruise walking through many goals reached while
# everything went well. No cell in it: it stays when the cells go.
CRUISE_PROGRESS_M = 0.30
CRUISE_NO_PROGRESS_S = 60.0
NO_PROGRESS = "no progress towards the goal"
# MAX_CRUISE_STALLS cruises in a row shorter than CRUISE_STALL_M (not arrived, no hand-off) end
# the attempt: the robot is stuck in front of a stretch it cannot walk, and every short cruise
# would otherwise reset the other stall checks.
CRUISE_STALL_M = 0.10
MAX_CRUISE_STALLS = 3
CRUISE_TRACK_STEP_M = 0.30      # spacing of the walked track kept for the retreat
CRUISE_BREADCRUMB_S = 1.0       # how often the GraphNav breadcrumb is tried
CRUISE_BATTERY_S = 5.0          # how often the battery is read
CRUISE_FALL_CHECK_S = 1.0       # how often the fall is checked
CRUISE_ARRIVAL_WAIT_S = 2.0     # at the goal: wait at most this for the command to end
CRUISE_SETTLE_S = 1.0           # after a stop: wait at most this for the robot to stand still
# Distance from the goal at which the cell counts as done and the next one is chosen. The robot
# walks it while the planning thread prepares the next cell (one cycle, ~0.3 s; 0.5 m is ~1.4 s at
# 0.35 m/s). If the next cell cannot be prepared in cruise (far, or none) the hand-off happens
# here and the next attempt starts with the robot on the last 0.5 m.
CRUISE_HANDOFF_M = 0.5
# A cell is also done as soon as attempt_common.CELL_SEEN_FRACTION of it is seen in the global
# map, wherever the robot is: the goal is only a place to see the cell from.
# When the target cell is done the cruise goes on. The planning thread (the only one touching
# graph, maps and cells) marks the cell, chooses the next one with the cell rules (only cells
# reached in cruise, see travel.graphnav_waypoint), its goal and the path, and keeps planning
# towards it (_prepare_next_cell, run by CruisePlanner.switch_job), while the robot walks the
# last confirmed stretch. The main thread only records the GraphNav waypoint of the cell done.
# If the next cell cannot be prepared the cruise ends with the hand-off. The main thread waits
# at most CRUISE_SWITCH_WAIT_S for it.
CRUISE_SWITCH_WAIT_S = 3.0
# The first command of a cruise comes from the first plan of the planning thread (the same
# cycle as every other): it starts if the plan confirms at least CRUISE_MIN_AHEAD_M (the
# rotation at the start, forward or backward, is in the plan: CruisePlanner._turns_within).
# If the plan does not allow to start, a block at once: another goal or cell (_first_plan).
FIRST_PLAN_WAIT_S = 3.0
# The attempt start (scan, seen check, local data into the graph, goal, path) is the first cycle
# of the planning thread (_start_in_thread), so the first plan can take this long. Without a path
# by then the start is tried once more, then the cell is left as unreachable for now (not a
# failure).
START_PLAN_WAIT_S = 10.0
START_TRIES = 2
# Gait in cruise: a lighter level only after the plans have asked for it this long, so the gait
# does not flip back and forth on mixed terrain.
GAIT_DOWN_HOLD_S = 2.0
# The locomotion_hint (AUTO <-> CRAWL) changes only after this long of plans asking for it, both
# ways: Spot makes a side step of 10-15 cm at every hint change while walking.
GAIT_HINT_HOLD_S = 3.0
# A plan starts where the robot was when the plan was made, and the robot walks on until it is
# read: it rejoins the new line with a short step if it is closer than this, otherwise the plan
# is skipped (the robot keeps walking the stretch sent) and the next plan starts from where it is.
CRUISE_REJOIN_MAX_M = 0.20


def stop_if_moving(env, reason):
    """If an attempt ended with the robot still walking (hand-off), stop it and wait until it
    stands. Before GraphNav, at the end of the exploration, after a failed attempt."""
    pc = getattr(env, '_moving_pc', None)
    if pc is None:
        return
    env._moving_pc = None
    pc.stop(reason)
    CruiseSteps._cruise_settle(pc)
    _close_track(env)


def _point_turns(plan):
    """The rotations on the spot checked by the planner, one signed angle per point of the
    confirmed stretch (None: not given, the shorter side; see motion.path_trajectory)."""
    return plan.get('turns')


def _point_flags(plan):
    """The backward flags of the confirmed stretch, one per point for PathCommand.send (the
    segment ending there; the first point, where the robot was, ends none)."""
    return [False] + list(plan['backward'])


def _main_timing(turn_t, poll_s, send_s):
    """The [CRUISE] Main thread line: interval between two turns of the cruise loop and what
    the network requests of a turn cost (feedback + pose, path sent). A turn longer than the
    planning period means some plans are never read."""
    ms = lambda a, q: f"{1000 * float(np.percentile(a, q)):.0f}" if len(a) else "-"
    dt = np.diff(turn_t) if len(turn_t) > 1 else np.zeros(0)
    return (f"[CRUISE] Main thread: turn every p50/p90 {ms(dt, 50)}/{ms(dt, 90)} ms, feedback + pose "
            f"{ms(poll_s, 50)}/{ms(poll_s, 90)} ms, path sent {ms(send_s, 50)}/{ms(send_s, 90)} ms "
            f"({len(turn_t)} turns, {len(send_s)} sends timed)")


def _close_track(env):
    """The trajectory of a cruise is recorded until the robot stops or the next command
    takes over: after a hand-off the robot is still walking, and that stretch belongs to the
    cruise too."""
    rec = getattr(env, '_moving_track', None)
    env._moving_track = None
    if rec is None:
        return
    recorder, target, seg_id = rec
    recorder.stop()
    with optional("[LOG] trajectory of the cruise"):
        append_trajectory(getattr(recorder, 'samples', []), 'cruise', target, seg_id)


def _along(polyline, x, y):
    """Distance along the polyline of the projection of (x, y) on its nearest segment."""
    best, best_s, s0 = np.inf, 0.0, 0.0
    for (ax, ay), (bx, by) in zip(polyline, polyline[1:]):
        abx, aby = bx - ax, by - ay
        L2 = abx * abx + aby * aby
        L = float(np.sqrt(L2))
        t = float(np.clip(((x - ax) * abx + (y - ay) * aby) / max(L2, 1e-12), 0.0, 1.0))
        d = float(np.hypot(x - ax - t * abx, y - ay - t * aby))
        if d < best:
            best, best_s = d, s0 + t * L
        s0 += L
    return best_s


_TIERS = ('PLAIN', 'MODERATE', 'HARD')


def _tier(grad, rough):
    """The level of motion.select_mobility_params, without choosing (and printing)."""
    plain_max, moderate_max = gait.slope_thresholds()
    if grad < plain_max and rough < gait.GAIT_PLAIN_ROUGH_MAX:
        return 'PLAIN'
    if grad < moderate_max and rough < gait.GAIT_MODERATE_ROUGH_MAX:
        return 'MODERATE'
    return 'HARD'


def _no_first_plan_why(bad, wait_s):
    """Why no first plan came within wait_s (bad: the (status, error) of the plans without
    data). Kept for the attempt (start_failure_reason), it ends up in the log and in the
    mission summary: a start that fails is a failure of the cell, the cause tells whether the
    graph or the computer was to blame."""
    errors = [e for st, e in bad if st == 'error']
    noscan = [e for st, e in bad if st == 'no_scan']
    return (f"no plan from the planning thread within {wait_s:.0f} s: "
            + (f"{len(errors)} cycles in error, the last: {errors[-1]}" if errors else
               f"{len(noscan)} cycles without the scan of Spot ({noscan[-1] or 'no cause'})" if noscan else
               "no cycle ended (thread busy or stuck)"))



def plan_stale_s():
    """No new plan for this long ends the cruise (PLAN_STALE_PERIODS planning periods)."""
    return PLAN_STALE_PERIODS * planning_cycle.plan_period()


def cruise_hold_s():
    """How long a command of the cruise lasts if no other one replaces it (the dead man)."""
    return max(motion.PATH_HOLD_S, plan_stale_s() + CRUISE_POLL_S)

class CellSwitch:
    """
    The change of goal or cell while walking, seen from the main thread of a cruise (_cruise).
    The planning thread prepares it (_prepare_next_cell when a cell is done, _on_no_path when
    the path is lost) and puts it in every plan ('switch', with an id) until it is applied here.

        ask(why, where)     the cell is done: the thread is asked for the next one (pending)
        take(plan)          the switch of the plan not applied yet, or None
        late(now)           beyond CRUISE_SWITCH_WAIT_S: the hand-off
        at_goal(now)        the robot reached the goal of the cell done while pending: said once
        apply(sw)           the switch: new goal or cell for the attempt, or the end of the cruise
    """

    def __init__(self, cruise, planner):
        self.cruise, self.planner = cruise, planner
        self.pending = False          # a cell done, the next one asked to the thread
        self.t0, self.why = 0.0, ""   # when and why it was asked
        self.last_id = None           # id of the last switch applied (it stays in the plans)
        self.waiting_logged = False
        self.report = False           # the first send towards the new goal or cell is still to come

    def ask(self, why, where):
        cruise = self.cruise
        self.planner.switch_job = functools.partial(
            cruise._prepare_next_cell, done=(cruise.target_row, cruise.target_col), why=why, where=where)
        self.pending, self.t0, self.why, self.waiting_logged = True, time.time(), why, False
        HANDOFF.start("next cell prepared in the planning thread -> first command towards it")

    def take(self, plan):
        sw = plan.get('switch')
        if sw is None or sw.get('id') == self.last_id or sw.get('kind') in ('start', 'seen', 'nogoal'):
            return None           # none, already applied, or the attempt start (see _first_plan)
        return sw

    def at_goal(self, now):
        # At the goal of the cell done: the next cell is on its way. Said once (a stop standing
        # on the goal, otherwise invisible in the log).
        if not self.waiting_logged:
            self.waiting_logged = True
            MISSION_STATS['cruise_switch_waits_at_goal'] = MISSION_STATS.get('cruise_switch_waits_at_goal', 0) + 1
            print(f"[CRUISE] At the goal of the cell done, {now - self.t0:.1f} s after asking the next "
                  f"cell: standing until it is prepared (at most {CRUISE_SWITCH_WAIT_S:.0f} s).")

    def late(self, now):
        """The reason of the hand-off if the next cell is not prepared within CRUISE_SWITCH_WAIT_S,
        else None."""
        if now - self.t0 <= CRUISE_SWITCH_WAIT_S:
            return None
        self.planner.switch_job = None
        MISSION_STATS['cruise_switch_timeouts'] = MISSION_STATS.get('cruise_switch_timeouts', 0) + 1
        HANDOFF.start("hand-off (end of the cruise -> first command of the next move)")
        return (f"cell done ({self.why}), the next one not prepared within {CRUISE_SWITCH_WAIT_S:.0f} s: "
                f"next cell while walking")

    def apply(self, sw):
        """The switch of a plan. Returns None when the cruise goes on (new goal or cell applied,
        the plan is handled as usual), otherwise (reason, handoff, no_path_end)."""
        cruise = self.cruise
        self.last_id = sw.get('id')
        self.planner.switch_info = None
        if sw.get('kind') == 'end':
            # No goal with a path and no cell to go on to (_on_no_path).
            if sw.get('left') is not None:
                cruise.env._attempt_left_unreachable = True
            return sw['reason'], False, True
        if sw.get('done') is None:
            # Prepared by the thread on a path lost (_on_no_path): another goal, or the next cell
            # with this one left as unreachable now.
            cruise._apply_switch(sw)
            self.report = True
            return None
        # The cell done (ask): the next cell, or the hand-off when it could not be prepared in
        # cruise (far: GraphNav; none).
        self.pending = False
        if sw.get('next') is None:
            HANDOFF.start("hand-off (end of the cruise -> first command of the next move)")
            return (f"{sw['where']}{sw['why']}: next cell while walking "
                    f"(not prepared in cruise: {sw.get('reason')})"), True, False
        cruise._apply_switch(sw)
        self.report = True
        return None


class _CruiseRun:
    """The state of one cruise, passed between its steps (CruiseSteps._cruise_*)."""

    def __init__(self, planner, tracker):
        self.planner, self.tracker = planner, tracker
        self.pc = self.state_client = self.recorder = None
        self.ids, self.track, self.t0 = [], [], 0.0
        self.start_in_place = self.gait0 = None     # the start of the first command
        self.switch = None
        self.reason = None               # set when the cruise ends: why
        self.arrived = self.handoff = self.no_path_end = False
        self.to_goal = False             # the stretch sent ends at the goal
        self.asked_block = None          # block_request asked, waiting for the new goal or cell
        self.spot_blocked, self.blocked_send = 0, -1   # sends Spot reported blocked, the last one counted
        self.n_plans = self.n_sends = self.bad = 0
        self.turn_t, self.poll_s, self.send_s = [], [], []     # main thread timing, see _main_timing
        self.last_version = 0
        self.last_plan_t = self.last_crumb_t = self.last_battery_t = self.last_fall_t = 0.0
        self.crumb = None                # the thread creating a GraphNav breadcrumb
        # Progress towards the goal (_cruise_progress): the goal it is measured on, the closest
        # the robot got to it, when it last got CRUISE_PROGRESS_M closer; progressed: at least
        # once in this cruise (the attempt counts the restarts in a row without it).
        self.goal_xy, self.best_d, self.progress_t = None, np.inf, 0.0
        self.progressed = False


class CruiseSteps:
    """Mixin of CellAttempt: the state is CellAttempt's, see its docstring for the map of the phases."""

    def _cruise_bundle_info(self):
        """Where and how the planner names its scan bundles (CruisePlanner.bundle)."""
        if self.mission_folder is None:
            return None
        return dict(folder=self.mission_folder, iteration=self.iteration,
                    cell=(self.target_row, self.target_col), loop_iter=self.loop_iter)

    def _cruise_gait(self, terrain):
        """
        Gait for the worst terrain of the first metre of the confirmed stretch. The level: a
        harder one at once, a lighter one only after GAIT_DOWN_HOLD_S of plans asking for it.
        The locomotion_hint (AUTO <-> CRAWL) changes only after GAIT_HINT_HOLD_S of plans asking
        for the new one, both ways; until then the new level's speed, friction and step go
        with the old hint. The state lives on env: it carries over the hand-offs.
        """
        if self.mobility_kwargs:
            return self.mobility_kwargs
        g, now = self.env, time.time()
        tier = _tier(*terrain)
        cur = getattr(g, '_gait_tier', None)
        if cur is not None and _TIERS.index(tier) < _TIERS.index(cur):
            if getattr(g, '_gait_down_since', None) is None:
                g._gait_down_since = now
            if now - g._gait_down_since < GAIT_DOWN_HOLD_S:
                tier = cur
            else:
                g._gait_down_since = None
        else:
            g._gait_down_since = None
        if tier != cur:
            g._gait_params = motion.select_mobility_params(*terrain)
            g._gait_tier = tier
        kwargs = dict(g._gait_params)
        hint = getattr(g, '_gait_hint', None)
        if hint is None:
            g._gait_hint = hint = kwargs['locomotion_hint']
        if kwargs['locomotion_hint'] != hint:
            if getattr(g, '_gait_hint_since', None) is None:
                g._gait_hint_since = now
            if now - g._gait_hint_since >= GAIT_HINT_HOLD_S:
                print(f"[GAIT] locomotion_hint {hint} -> {kwargs['locomotion_hint']} after "
                      f"{now - g._gait_hint_since:.1f} s of plans asking for it.")
                g._gait_hint, g._gait_hint_since = kwargs['locomotion_hint'], None
            else:
                kwargs['locomotion_hint'] = hint
        else:
            g._gait_hint_since = None
        return kwargs

    def _start_in_thread(self, planner, scan, robot):
        """
        In the planning thread (CruisePlanner.switch_job of the first cycle):
        the attempt start on the fresh scan of the cycle -- cell already seen? local data into
        the graph and the edges of the areas with new data, robot node, goal and path (the same
        steps of attempt_scan) -- then the cycle plans on that path. The
        main thread waits for the first plan (_first_plan) and does not touch graph and maps.
        Returns the 'switch' of the plan: kind 'start' with the path, 'seen', or 'nogoal'.
        """
        t0 = time.perf_counter()
        self.robot_x, self.robot_y, self.robot_yaw = robot
        self.scan = scan
        HANDOFF.mark("first scan of the planning thread")
        if self._cell_already_seen():
            return dict(kind='seen')
        HANDOFF.mark("seen check")
        self._local_data_into_graph(scan)
        if self._goal_and_path(scan) is FAILED or not self.path_waypoints:
            return dict(kind='nogoal')
        self._reset_counters()
        self.loop_iter = 1          # the cruise is the first turn (_reset_counters puts 0)
        global_maps.save_global_maps(self.global_grid, self.mission_folder)
        HANDOFF.mark("attempt counters")
        planner.set_path([self.robot_node_id] + [w[0] for w in self.path_waypoints], self.goal_id)
        self._thread_goals(planner)
        return dict(kind='start', prep_s=time.perf_counter() - t0)

    def _can_start_in_thread(self):
        """The attempt can run: a frontier tracker with the planning mode."""
        return self.verification_tracker is not None and hasattr(self.verification_tracker, 'start_planning')

    def _first_plan(self, planner):
        """The planner starts and its first plan (with data) is the first turn
        of the attempt. The plan if the robot can start on it (confirmed stretch, rotation towards
        the first node clear). A plan that does not allow to start is a block at once
        (_block_goal): the thread chooses another goal or cell and its plan is taken. None if no
        usable plan comes in time, or no goal is left (the planning is stopped). Leaves the
        robot pose, scan, snapshot, frontier and polyline of the plan."""
        tracker = self.verification_tracker
        tracker.start_planning(planner, planning_cycle.plan_period())
        t0, plan, last = time.time(), None, None
        wait_s = START_PLAN_WAIT_S if planner.switch_job == self._start_in_thread else FIRST_PLAN_WAIT_S
        bad, why, asked = [], None, None
        self._block_chain = None
        while time.time() - t0 < wait_s:
            time.sleep(CRUISE_POLL_S)
            tracker.raise_if_failed()            # a bug in the planning thread goes up from here
            p = tracker.get_plan()
            if p is None or p.get('version') == last:
                continue
            last = p.get('version')
            if p.get('status') in ('no_scan', 'error'):
                # A plan without data or with an error is logged, so a failed start says why.
                bad.append((p.get('status'), p.get('error', '')))
                print(f"[CRUISE] First plan {last}: {p.get('status')} {p.get('error', '')}")
                continue
            plan, why = p, None
            self.robot_x, self.robot_y, self.robot_yaw = plan['robot']
            if planner.last_scan is not None:
                self.scan, self.snap = planner.last_scan, planner.last_snap
            self.frontier, self.polyline = plan['frontier'], plan['polyline']
            sw = plan.get('switch')
            if sw is not None and sw.get('kind') in ('start', 'seen', 'nogoal'):
                planner.switch_info = None
                if sw['kind'] in ('seen', 'nogoal'):
                    tracker.stop_planning()
                    return sw['kind']
                sw = None
            if sw is not None and sw.get('kind') == 'end':
                planner.switch_info = None
                if sw.get('left') is not None:
                    self.env._attempt_left_unreachable = True
                why = sw.get('reason')
                break
            if sw is not None and sw.get('kind') in ('goal', 'cell'):
                planner.switch_info = None
                self._apply_switch(sw)
                asked = None
            if plan['status'] == 'no_path' and planner.no_path_job is not None:
                continue                  # the thread is choosing another goal or cell
            if plan['status'] != 'ok':
                why = f"first plan '{plan['status']}'"
                break
            if plan['advance'] < CRUISE_MIN_AHEAD_M:
                f = plan['frontier']
                why = (f"first plan: {plan['advance']:.2f} m confirmed ("
                       + (f"rotation not clear at node {plan['turn_stop']}" if plan['turn_stop'] else f['reason']) + ")")
                if asked is None and self._block_goal(planner, why, plan['robot'][:2]):
                    asked, t0 = why, time.time()     # the new goal gets its own wait
                if asked is not None:
                    continue
                if self._block_chain and self._block_chain[2] > BLOCK_STILL_MAX:
                    why = f"{BLOCKED_ON_SPOT}: {why}"
                break
            break
        moving = getattr(self.env, '_moving_pc', None) is not None
        if plan is None:
            why = self.start_failure_reason = _no_first_plan_why(bad, wait_s)
        elif why is None and (plan['status'] != 'ok' or plan['advance'] < CRUISE_MIN_AHEAD_M):
            why = (f"first plan '{plan['status']}', {plan['advance']:.2f} m confirmed: no other goal "
                   f"in {wait_s:.0f} s")
        if why is not None and plan is not None:
            self.start_failure_reason = why
            if asked is not None:
                self.env._attempt_left_unreachable = True     # blocked: the cell left for later
        if why is None and moving and len(plan['confirmed']) > 1:
            self._say_turn_while_walking(plan)
        if why is None:
            MISSION_STATS['thread_first_turns'] = MISSION_STATS.get('thread_first_turns', 0) + 1
            return plan
        tracker.stop_planning()
        MISSION_STATS['thread_first_turn_fallbacks'] = MISSION_STATS.get('thread_first_turn_fallbacks', 0) + 1
        print(f"[CRUISE] The attempt does not start in cruise ({why}).")
        if moving:
            stop_if_moving(self.env, "first plan not usable while walking")
        return None

    def _say_turn_while_walking(self, plan):
        """Robot still walking (hand-off): a log line if the first command of the new cell turns
        on the spot (beyond PATH_START_IN_PLACE_DEG), inside the command, without stopping."""
        (ax, ay), (bx, by) = plan['confirmed'][:2]
        back = bool(plan['backward'] and plan['backward'][0])
        dyaw = np.degrees(motion._angle_diff(np.arctan2(by - ay, bx - ax) + (np.pi if back else 0.0),
                                             self.robot_yaw))
        if abs(dyaw) > motion.PATH_START_IN_PLACE_DEG:
            print(f"[CRUISE] {dyaw:+.0f} deg to turn towards the next cell: on the spot inside the new "
                  f"command, without stopping first" + (" (then tail first)" if back else "") + ".")

    def _new_planner(self, goal_id, path_ids, thread_goals=True):
        """The planning cycle of a cruise of this attempt: towards goal_id along path_ids, scan
        bundles, share seen of the target cell; with thread_goals the new goal or cell chosen by
        the thread itself (_thread_goals: needs the counters of the attempt, see _reset_counters;
        at the attempt start in the thread _start_in_thread sets it)."""
        planner = planning_cycle.CruisePlanner(self.local_grid, self.global_grid, self.prm_graph,
                                               self._cruise_state_client(), goal_id, path_ids)
        planner.bundle = self._cruise_bundle_info()
        planner.seen_cell = self._seen_cell()
        if thread_goals:
            self._thread_goals(planner)
        return planner

    def _cruise_from_start(self):
        """The attempt start in the thread: the planner starts with a
        placeholder path at the robot node, its first cycle runs _start_in_thread. Returns as
        _cruise: STOP (cell already seen, arrival, hand-off), FAILED (no goal), None (no first
        plan to start with), CONTINUE (the cruise ended for an exception)."""
        start = self.prm_graph.robot_node if self.prm_graph.robot_node in self.prm_graph.nodes \
            else next(iter(self.prm_graph.nodes))
        planner = self._new_planner(start, [start], thread_goals=False)
        planner.switch_job = self._start_in_thread
        return self._cruise(planner)

    def _cruise(self, planner):
        """The cruise (see the module docstring), the first command from the first plan of the
        planning thread (_first_plan). Returns STOP (cell seen, arrival, hand-off), FAILED (no
        goal; no path to any goal of the cell; MAX_CRUISE_STALLS), None (the first plan does not
        allow to start and no other goal did), CONTINUE (ended for an exception: see
        cruise_end_reason).

        One turn of the loop (_cruise_turn): read Spot's feedback, the periodic checks, take
        the new plan of the planning thread, and send its confirmed stretch -- or end the
        cruise (c.reason) for an arrival, a hand-off to the next cell or an exception."""
        plan0 = self._first_plan(planner)
        # Seen or no goal: only computations, no command of this attempt -- the robot keeps
        # walking if it was (hand-off), as an attempt that ends before its first command.
        if plan0 == 'seen':
            self._seen_only, self.loop_iter = True, 0
            return STOP
        if plan0 == 'nogoal':
            self.loop_iter = 0
            return FAILED
        if plan0 is None:
            return None
        c = self._cruise_setup(planner, plan0)
        try:
            self._cruise_first_send(c, plan0)
            while c.reason is None:
                self._cruise_turn(c)
        finally:
            self._cruise_stop(c)
        return self._cruise_outcome(c)

    # --- the steps of the cruise, in the order they run --------------------------------------
    def _cruise_setup(self, planner, plan0):
        """The state of one cruise (_CruiseRun) from the first plan: path, command, recorder;
        the previous command of a hand-off is replaced by this cruise's."""
        c = _CruiseRun(planner, self.verification_tracker)
        c.ids = [planner.path_ids[0]] + list(plan0['ids'])
        adv, turn_stop = plan0['advance'], plan0['turn_stop']
        c.gait0 = self._cruise_gait(plan0['terrain'])
        path_len = float(sum(np.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(self.polyline, self.polyline[1:])))
        c.to_goal = turn_stop is None and adv >= path_len - 0.01
        HANDOFF.mark("cruise setup")
        print(f"[CRUISE] Start from node {self.robot_node_id} towards the goal "
              f"({self.target_x:.2f}, {self.target_y:.2f}): {len(c.ids) - 1} nodes, {path_len:.2f} m, "
              f"{adv:.2f} m confirmed" + (f" (rotation not clear at node {turn_stop})" if turn_stop else "") + ".")

        c.tracker.clear_path()
        # Robot still walking from the previous cell (hand-off): this command replaces that
        # one, turning while walking within PATH_START_IN_PLACE_DEG, beyond it on the spot
        # inside the command.
        c.start_in_place = (motion.PATH_START_IN_PLACE_DEG if getattr(self.env, '_moving_pc', None) is not None
                            else motion.LEG_START_IN_PLACE_DEG)
        t_hand = getattr(self.env, '_handoff_t', None)
        self.env._handoff_t = None
        if t_hand is not None and getattr(self.env, '_moving_pc', None) is not None:
            print(f"[CRUISE] Hand-off: this cruise starts {time.time() - t_hand:.1f} s after the previous "
                  f"one ended, with the robot still walking.")
        self.env._moving_pc = None
        _close_track(self.env)
        c.state_client = self._cruise_state_client()
        planner.robot_state_client = c.state_client
        c.pc = motion.PathCommand(self.command_client, c.state_client)
        c.recorder = BodyTiltRecorder(c.state_client)
        c.recorder.start()
        c.t0 = time.time()
        c.track = [(self.robot_x, self.robot_y)]
        c.switch = CellSwitch(self, planner)
        c.last_plan_t = c.last_crumb_t = c.last_battery_t = c.last_fall_t = c.progress_t = c.t0
        return c

    def _cruise_first_send(self, c, plan0):
        """The confirmed stretch of the first plan, with its gait (_cruise_setup)."""
        c.pc.send(plan0['confirmed'], hold_s=cruise_hold_s(), start_in_place_deg=c.start_in_place,
                  backward=_point_flags(plan0),
                  turns=_point_turns(plan0), **c.gait0)
        HANDOFF.report("first send")
        c.n_sends += 1
        self._visit_after_send()
        c.last_version = plan0['version']       # the planner is running already

    def _cruise_turn(self, c):
        """One turn of the cruise: feedback, checks, the new plan and its send. Ends the cruise
        by setting c.reason."""
        self._wait_for_plan(c.tracker, c.last_version)
        now = time.time()
        r = self._cruise_feedback(c, now)
        if c.reason is not None:
            return
        self._cruise_checks(c, now)
        if c.reason is not None:
            return
        taken = self._cruise_take_plan(c)
        if taken is None:
            return
        plan, now = taken
        if self._cruise_follow_switch(c, plan, r, now):
            return
        if plan['status'] == 'no_path':
            if c.planner.no_path_job is not None:
                return      # the thread is choosing another goal or cell: the robot walks the stretch
            c.reason, c.no_path_end = "no path in the graph to the goal and no other goal in the cell", True
            return
        self._cruise_on_plan(c, plan, r)

    def _cruise_feedback(self, c, now):
        """Spot's feedback on the command: the track, the arrival, Spot reporting the point
        blocked, the command ending. Returns the feedback (motion.PathCommand.poll)."""
        c.turn_t.append(now)
        r = c.pc.poll()
        c.poll_s.append(time.time() - now)
        if r['x'] is not None and np.hypot(r['x'] - c.track[-1][0], r['y'] - c.track[-1][1]) >= CRUISE_TRACK_STEP_M:
            c.track.append((r['x'], r['y']))
        st = r['status']
        if st == 'arrived' and c.switch.pending:
            c.switch.at_goal(now)
        elif st == 'arrived' and c.to_goal:
            c.reason, c.arrived = "arrived at the goal", True
            return r
        if st == 'moving' and c.n_sends > c.blocked_send:
            c.spot_blocked = 0
        if st == 'blocked' and c.blocked_send != c.n_sends:
            # Spot reports the point blocked, the robot still: once, the next plan sends
            # again; again on a later send, a block (_block_goal).
            c.blocked_send, c.spot_blocked = c.n_sends, c.spot_blocked + 1
            if c.spot_blocked >= 2 and c.asked_block is None:
                why = "Spot reports the point blocked again"
                if self._block_goal(c.planner, why, (r['x'], r['y'])):
                    c.asked_block = why
        # Waiting for the next goal after a block, the robot stands at the end of its
        # stretch: its command may end meanwhile.
        waiting = ((st == 'blocked' and (c.spot_blocked < 2 or c.asked_block is not None))
                   or (st == 'expired' and c.asked_block is not None))
        if st not in ('moving', 'near_goal', 'arrived', 'comm_error') and not waiting:
            c.reason = {'off_path': "too far from the path",
                        'blocked': "Spot reports the point blocked",
                        'expired': "command expired (no new send in time)",
                        'stopped': "command replaced or robot frozen"}.get(st, st)
        return r

    def _cruise_progress(self, c, now):
        """Progress towards the goal (CRUISE_PROGRESS_M closer in a straight line than so far; a
        new goal starts its own count): the end of the cruise after CRUISE_NO_PROGRESS_S without."""
        goal = (float(self.target_x), float(self.target_y))
        rx, ry = c.track[-1]
        d = float(np.hypot(rx - goal[0], ry - goal[1]))
        if c.goal_xy is None or np.hypot(goal[0] - c.goal_xy[0], goal[1] - c.goal_xy[1]) > 0.01:
            c.goal_xy, c.best_d, c.progress_t = goal, d, now
        elif d <= c.best_d - CRUISE_PROGRESS_M:
            c.best_d, c.progress_t, c.progressed = d, now, True
        if now - c.progress_t > CRUISE_NO_PROGRESS_S:
            c.reason = (f"{NO_PROGRESS} ({goal[0]:.2f}, {goal[1]:.2f}) for {CRUISE_NO_PROGRESS_S:.0f} s "
                        f"(closest {c.best_d:.2f} m, now {d:.2f} m)")

    def _cruise_checks(self, c, now):
        """The checks made every few seconds: progress towards the goal, fall, battery; and the
        GraphNav breadcrumb."""
        self._cruise_progress(c, now)
        if c.reason is not None:
            return
        # Fall: the cruise ends, the attempt gets the robot up and backs away before the
        # next cruise (CellAttempt.run, _prepare_for_thread).
        if now - c.last_fall_t >= CRUISE_FALL_CHECK_S:
            c.last_fall_t = now
            try:
                fall = motion.check_fall(c.state_client)
            except ROBOT_ERRORS:
                fall = None            # not readable now: checked again in CRUISE_FALL_CHECK_S
            if fall is not None and fall.get('fallen'):
                c.reason = f"fall ({fall.get('reason', '')})"
                return
        if now - c.last_battery_t >= CRUISE_BATTERY_S:
            c.last_battery_t = now
            if battery_return_due():
                c.reason = "low battery"
                return
        # The GraphNav waypoint is created in another thread: it can take more than a
        # second, and meanwhile the main thread must keep reading plans and sending.
        if now - c.last_crumb_t >= CRUISE_BREADCRUMB_S and (c.crumb is None or not c.crumb.is_alive()):
            c.last_crumb_t = now
            k = min(c.planner._seg, len(c.planner.path_ids) - 1)
            c.crumb = threading.Thread(
                target=map_recording.graphnav_drop_breadcrumb, daemon=True,
                args=(self.env, self.recordingInterface, self.robot_state_client,
                      c.planner.path_ids[k], self.target_row, self.target_col))
            c.crumb.start()

    def _cruise_take_plan(self, c):
        """(plan, now): the new plan of the planning thread, or None if there is none yet or it
        has no data (too long without one ends the cruise). A bug in the planning thread is
        raised here, towards the emergency procedure."""
        now = time.time()
        c.tracker.raise_if_failed()
        plan = c.tracker.get_plan()
        if plan is None or plan['version'] == c.last_version:
            if now - c.last_plan_t > plan_stale_s():
                c.reason = f"no new plan for {now - c.last_plan_t:.1f} s"
            return None
        c.last_version = plan['version']
        c.n_plans += 1
        if plan['status'] in ('no_scan', 'error'):
            c.bad += 1
            print(f"[CRUISE] Plan {c.last_version}: {plan['status']} {plan.get('error', '')}")
            if c.bad >= CRUISE_BAD_PLANS:
                c.reason = f"{c.bad} plans in a row without data ({plan['status']})"
            return None
        c.bad, c.last_plan_t = 0, now
        return plan, now

    def _cruise_follow_switch(self, c, plan, r, now):
        """The change of goal or cell while walking (CellSwitch): waiting for it, the robot
        walks the stretch of every plan; when it comes, the cruise goes on towards it. True if
        this turn ends here."""
        sw = c.switch.take(plan)
        if c.switch.pending and sw is None:
            if plan['status'] == 'ok' and len(plan.get('confirmed', [])) > 1:
                # The stretch sent follows the confirmed one of every plan (it may get
                # shorter), whole (no dead man: the robot walks it while waiting).
                c.pc.send(plan['confirmed'], hold_s=None, backward=_point_flags(plan), turns=_point_turns(plan),
                          **self._cruise_gait(plan['terrain']))
                c.n_sends += 1
                self._log_plan(plan, r, "waiting for the next cell")
            reason = c.switch.late(now)
            if reason is not None:
                c.reason, c.handoff = reason, True
            return True
        if sw is not None:
            end = c.switch.apply(sw)
            if end is not None:
                c.reason, c.handoff, c.no_path_end = end
                return True
            c.to_goal, c.asked_block = False, None
        return False

    def _cruise_on_plan(self, c, plan, r):
        """A plan with a path: the hand-off to the next cell if the goal is reached or the cell
        seen, the end of the confirmed stretch (arrival or block), or the send of the stretch."""
        rx, ry = (r['x'], r['y']) if r['x'] is not None else plan['robot'][:2]
        ahead = plan['advance'] - _along(plan['polyline'], rx, ry)
        self._log_plan(plan, r)
        # The new stretch must start where the robot is. Every plan starts where the robot
        # was when the plan was made (planning_cycle.CruisePlanner.pose_now): if it is
        # still far from the new path, the plan is a moment old -- the robot keeps
        # walking the stretch sent (safe up to its frontier) and the next plan starts
        # from where it is.
        off = motion.distance_from_polyline(rx, ry, plan['confirmed'])
        if off > CRUISE_REJOIN_MAX_M:
            MISSION_STATS['cruise_stale_plans'] = MISSION_STATS.get('cruise_stale_plans', 0) + 1
            return
        why, where = self._handoff_why(plan, rx, ry, ahead)
        if why is not None:
            # The last send covers the whole confirmed stretch (dead man of the
            # trajectory time, as a leg): the robot walks it while the next cell is
            # prepared (in the planning thread, or by the next attempt).
            c.pc.send(plan['confirmed'], hold_s=None, backward=_point_flags(plan), turns=_point_turns(plan),
                      **self._cruise_gait(plan['terrain']))
            c.n_sends += 1
            self.env._handoff_t = time.time()
            if self._can_switch():
                c.switch.ask(why, where)
                return
            c.reason, c.handoff = f"{where}{why}: next cell while walking", True
            HANDOFF.start("hand-off (end of the cruise -> first command of the next move)")
            return
        if ahead < CRUISE_MIN_AHEAD_M:
            self._cruise_stretch_ends(c, plan, rx, ry, ahead)
            return
        c.to_goal = plan['to_goal']
        t_send = time.time()
        c.pc.send(plan['confirmed'], hold_s=cruise_hold_s(), backward=_point_flags(plan), turns=_point_turns(plan),
                  **self._cruise_gait(plan['terrain']))
        c.send_s.append(time.time() - t_send)
        c.n_sends += 1
        if c.switch.report:
            HANDOFF.report("first send towards the next cell")
            c.switch.report = False
        self._visit_after_send()

    def _handoff_why(self, plan, rx, ry, ahead):
        """(why, where): why the cell is done and the next one can be prepared while walking,
        None if not yet; where = "in the cell, " if the robot is inside the target cell.
        The cell seen enough (CELL_SEEN_FRACTION of it in the global map; with the serpentine
        the disc of the goal's point, cells.goal_seen_fraction), wherever the robot is; or the goal confirmed and within CRUISE_HANDOFF_M; or the frontier stopping for an
        obstacle (roughness, slope) with the goal within GOAL_REACHED_TOLERANCE_M along the
        path, the arrival accepted with the robot standing too."""
        to_go = (sum(float(np.hypot(b[0] - a[0], b[1] - a[1]))
                     for a, b in zip(plan['polyline'], plan['polyline'][1:]))
                 - _along(plan['polyline'], rx, ry))
        seen = plan.get('cell_seen')
        if seen is not None and seen >= attempt_common.CELL_SEEN_FRACTION:
            MISSION_STATS['cruise_seen_handoffs'] = MISSION_STATS.get('cruise_seen_handoffs', 0) + 1
            what = "goal surroundings" if getattr(self.env, 'goal_mode', 'cells') in POINT_GOAL_MODES else "cell"
            return (f"{what} seen {100 * seen:.0f}% (threshold {100 * attempt_common.CELL_SEEN_FRACTION:.0f}%), "
                    f"{to_go:.2f} m from the goal"), ""
        # The arrival is the distance from the goal, inside the target cell or not: a goal on
        # the cell border with an obstacle just beyond it leaves the robot outside the cell for
        # good.
        where = "in the cell, " if self.env.is_point_in_cell(rx, ry, self.target_row, self.target_col) else ""
        f = plan['frontier']
        if plan['to_goal'] and to_go <= CRUISE_HANDOFF_M:
            return f"{to_go:.2f} m from the goal", where
        # The robot on the goal while the path goes round (a goal chosen while walking, close
        # to the node behind the robot: the path from the edge goes to its end node, back and
        # then to the goal): arrived, by the same straight-line tolerance as the frontier
        # (frontier.py). Isaac 30-11 11:41, boscaglia: 1.5-3 min turning on the spot 0.1-0.3 m
        # from the goal, the path 2.4-3.8 m long.
        gx, gy = plan['polyline'][-1]
        straight = float(np.hypot(rx - gx, ry - gy))
        if straight <= P.GOAL_REACHED_TOLERANCE_M < to_go:
            MISSION_STATS['cruise_straight_arrivals'] = MISSION_STATS.get('cruise_straight_arrivals', 0) + 1
            return (f"{straight:.2f} m from the goal in a straight line (the path goes round, "
                    f"{to_go:.2f} m): within the arrival tolerance of {P.GOAL_REACHED_TOLERANCE_M:.2f} m"), where
        if (not plan['to_goal'] and to_go <= P.GOAL_REACHED_TOLERANCE_M
                and (f['reason'] in ('obstacle', 'roughness', 'slope') or ahead < CRUISE_MIN_AHEAD_M)):
            return (f"{to_go:.2f} m from the goal, the last stretch closed by "
                    + (f"rotation not clear at node {plan['turn_stop']}" if plan['turn_stop'] else f['reason'])
                    + f": within the arrival tolerance of {P.GOAL_REACHED_TOLERANCE_M:.2f} m"), where
        return None, where

    def _cruise_stretch_ends(self, c, plan, rx, ry, ahead):
        """The confirmed stretch ends just ahead of the robot: arrived if it ends at the goal,
        otherwise no way on from here -- a block at once (_block_goal), the planning thread
        chooses the next goal or cell and the same cruise goes on towards it."""
        if plan['to_goal']:
            c.reason, c.arrived = "arrived at the goal", True
            self._cruise_finish_command(c.pc)
            return
        f = plan['frontier']
        why = (f"the confirmed stretch ends {max(ahead, 0.0):.2f} m ahead ("
               + (f"rotation not clear at node {plan['turn_stop']}" if plan['turn_stop']
                  else f['reason']) + ")")
        if c.asked_block is not None or self._block_goal(c.planner, why, (rx, ry)):
            c.asked_block = c.asked_block or why
            return
        still = getattr(self, '_block_chain', None)
        c.reason = f"{BLOCKED_ON_SPOT}: {why}" if still and still[2] > BLOCK_STILL_MAX else why

    def _cruise_stop(self, c):
        """End of the cruise, whatever ended it (an exception too): the robot stopped unless it
        walks on into the next cell (hand-off) or arrived; planning stopped; timing, track."""
        self._visit_after_send()     # cruise ended before a send towards the next cell
        if c.handoff:
            self.env._moving_pc = c.pc          # still walking to the goal: the hand-off
        elif not c.arrived:
            c.pc.stop(f"end of the cruise: {c.reason}")
            self._cruise_settle(c.pc)
            # Photos of what the robot had in front when the cruise stopped on the terrain.
            if c.reason and re.search(r'obstacle|slope|roughness', c.reason):
                photos.capture(f"cruise_it{self.iteration:03d}_cell{self.target_row}_{self.target_col}_"
                               f"{self.loop_iter:03d}_{time.strftime('%H-%M-%S')}",
                               extra={'reason': c.reason})
        c.tracker.stop_planning()
        print(_main_timing(c.turn_t, c.poll_s, c.send_s))
        if hasattr(c.state_client, 'summary'):
            print(f"[CRUISE] {c.state_client.summary()}")
        if c.crumb is not None:
            c.crumb.join(timeout=5.0)
        self.env._moving_track = (c.recorder, (self.target_x, self.target_y),
                                  [self.iteration, self.target_row, self.target_col, self.loop_iter,
                                   c.ids[0], self.goal_id])
        if not c.handoff:
            _close_track(self.env)

    def _cruise_outcome(self, c):
        """What the attempt does after the cruise: STOP, FAILED, or _after_cruise's outcome
        (see _cruise); MAX_CRUISE_STALLS cruises in a row that hardly walked fail the cell."""
        self.cruise_end_reason = c.reason
        self.cruise_progressed = c.progressed or c.arrived or c.handoff
        outcome = self._after_cruise(c.planner, c.track, c.t0, c.reason, c.n_plans, c.n_sends, c.pc, c.handoff)
        if c.arrived or c.handoff or c.pc.travelled >= CRUISE_STALL_M:
            self.cruise_stalls = 0
        else:
            self.cruise_stalls += 1
            if self.cruise_stalls >= MAX_CRUISE_STALLS:
                MISSION_STATS['cruise_stalls'] = MISSION_STATS.get('cruise_stalls', 0) + 1
                print(f"[STALL] {self.cruise_stalls} cruises in a row of less than "
                      f"{CRUISE_STALL_M:.2f} m towards ({self.target_x:.2f}, {self.target_y:.2f}): "
                      f"the way confirmed at the start is not one the cruise can walk. I give up "
                      f"entering ({self.target_row},{self.target_col}) from here.")
                return FAILED
        if c.no_path_end:
            print(f"[CRUISE] Attempt on cell ({self.target_row},{self.target_col}) ended: no path in "
                  f"the graph to any goal of the cell from here.")
            return FAILED
        if c.handoff:
            self._handoff = True
            MISSION_STATS['cruise_handoffs'] = MISSION_STATS.get('cruise_handoffs', 0) + 1
            return STOP
        if c.arrived:
            return STOP
        return outcome

    def _cruise_state_client(self):
        """The robot state client the cruise reads the pose and the feedback with."""
        return self.robot_state_client

    def _wait_for_plan(self, tracker, last_version):
        """Between two turns of the cruise loop: until a new plan is published, at most
        CRUISE_POLL_S (the feedback is read at every turn, and the latest plan taken).
        A bug in the planning thread wakes the wait and is raised here (raise_if_failed)."""
        tracker.wait_plan(last_version, CRUISE_POLL_S)
        tracker.raise_if_failed()

    def _block_goal(self, planner, why, xy):
        """No way on towards the goal for the main thread: the planning thread treats the goal
        as one without a path at its next cycle (CruisePlanner.block_request -> _on_no_path:
        another goal in the cell, or the next cell). False if the thread cannot choose goals, or
        after BLOCK_STILL_MAX blocks with the robot at xy still (blocked on the spot)."""
        if planner.no_path_job is None:
            return False
        chain = getattr(self, '_block_chain', None)
        if xy[0] is None:
            xy = (self.robot_x, self.robot_y)
        if chain is not None and np.hypot(xy[0] - chain[0], xy[1] - chain[1]) < BLOCK_STILL_M:
            chain = (chain[0], chain[1], chain[2] + 1)
        else:
            chain = (xy[0], xy[1], 1)
        self._block_chain = chain
        if chain[2] > BLOCK_STILL_MAX:
            MISSION_STATS['cruise_blocked_on_spot'] = MISSION_STATS.get('cruise_blocked_on_spot', 0) + 1
            print(f"[CRUISE] {BLOCKED_ON_SPOT.capitalize()}: {BLOCK_STILL_MAX} goals left without the robot "
                  f"moving {BLOCK_STILL_M:.2f} m, no other goal asked for ({why}).")
            return False
        planner.block_request = why
        MISSION_STATS['cruise_blocks'] = MISSION_STATS.get('cruise_blocks', 0) + 1
        print(f"[CRUISE] Block: {why}. The goal ({self.target_x:.2f}, {self.target_y:.2f}) is left, "
              f"the planning thread chooses the next one.")
        return True

    def _log_plan(self, plan, r, note=None):
        """The [CRUISE] Plan line of a plan: confirmed stretch ahead and why it ends, path,
        timings of the cycle phases, deviation, share of the cell seen, terrain of the first
        metre (the gait comes from it), edges updated."""
        rx, ry = (r['x'], r['y']) if r['x'] is not None else plan['robot'][:2]
        ahead = plan['advance'] - _along(plan['polyline'], rx, ry)
        f = plan['frontier']
        print(f"[CRUISE] Plan {plan['version']}" + (f" ({note})" if note else "") + f": {ahead:.2f} m confirmed ahead"
              + (" up to the goal" if plan['to_goal'] else f" ({f['reason']})")
              + (f", rotation not clear at node {plan['turn_stop']}" if plan['turn_stop'] else "")
              + f", {len(plan['ids'])} nodes to the goal"
              + (", PATH CHANGED" if plan['replanned'] else "")
              + f" | cycle {plan['cycle_s']:.2f} s"
              + (" (" + " ".join(f"{k} {v:.2f}" for k, v in plan['phases'].items()) + ")"
                 if plan.get('phases') else "")
              + (f", Spot grid +{plan['grid_dt']:.2f} s" if plan.get('grid_dt') is not None else "")
              # how long the plan waited before the main thread read it
              + (f", read after {1000 * (time.time() - plan['time']):.0f} ms" if plan.get('time') else "")
              + f", robot at {100 * r['deviation']:.0f} cm from the line"
              + (f", goal area seen {100 * plan['cell_seen']:.0f}%" if plan.get('cell_seen') is not None else "")
              # The terrain the gait is chosen from (first GAIT_LOOKAHEAD_M of the confirmed
              # stretch): worst slope (90th percentile of the plane, along or across) and
              # roughness -- to compare with the ground under the feet (gpe, trajectory.csv).
              + (f", terrain {np.degrees(np.arctan(plan['terrain'][0])):.1f} deg "
                 f"rough {100 * plan['terrain'][1]:.1f} cm" if plan.get('terrain') else "")
              + (" | edges: slopes {0} recomputed, {1} kept, {2} untouched, {3} out (live scan)".format(*plan['edges'])
                 + (f", {plan['edges'][4]} nodes pruned" if plan['edges'][4] else "")
                 if plan.get('edges') else ""))

    def _thread_goals(self, planner):
        """The planner chooses itself the new goal (or cell) when the path is lost
        (_on_no_path), with the state of the attempt."""
        planner.target_cell = (self.target_row, self.target_col)
        planner.tried_goals = list(self.tried_goals)
        planner.repicks = self.goal_repicks
        planner.no_path_job = self._on_no_path

    def _can_switch(self):
        """The next cell can be prepared in cruise: the cell rules of the mission at hand."""
        return getattr(self.env, '_cell_rules', None) is not None

    def _goal_with_path(self, row, col, scan, robot, next_id, exclude):
        """In the planning thread: the goal of cell (row, col) (goal.find_best_point_in_cell,
        reachable from next_id) and the path to it, up to GOAL_REPICK_CANDIDATES points.
        (ids, goal_id, x, y), ids None if no goal has a path; the points tried go into exclude."""
        env, prm, gm = self.env, self.prm_graph, self.global_map
        mission_prm.restrict_planning_to_explored_cells(prm, env, row, col, (robot[0], robot[1]))

        reachable = prm.reachable_from(next_id, gm, geometry.PRM_EDGE_SAFETY_MARGIN_M)
        for _k in range(P.GOAL_REPICK_CANDIDATES):
            tx, ty, _vs, _rs = goal_choice.find_best_point_in_cell(
                robot[0], robot[1], env, row, col, scan.pts, scan.od, self.sampler,
                global_map=gm, exclude=exclude, reachable=reachable)
            if tx is None or ty is None:
                break
            gid = prm.add_stop_node(tx, ty, gm, geometry.PRM_EDGE_SAFETY_MARGIN_M,
                                    label=f"goal of cell ({row},{col}), chosen while walking", is_robot=False)
            ids = prm.find_path_dijkstra(next_id, gid)
            if ids is not None:
                return ids, gid, float(tx), float(ty)
            exclude.append((float(tx), float(ty)))
        return None, None, None, None

    @staticmethod
    def _planner_to(planner, prev_id, next_id, ids, gid, cell):
        """The planner goes on along ids towards goal gid of cell, keeping the edge being walked."""
        planner.set_path(([prev_id] if prev_id != next_id else []) + list(ids), gid)
        if planner.seen_cell is not None:
            planner.seen_cell = (planner.seen_cell[0], cell[0], cell[1])
        if planner.bundle is not None:
            planner.bundle = dict(planner.bundle, cell=tuple(cell))
        if tuple(cell) != tuple(getattr(planner, 'target_cell', cell)):
            planner.target_cell, planner.tried_goals, planner.repicks = tuple(cell), [], 0

    def _waypoints(self):
        """Our GraphNav waypoints by position (map_recording.manual_waypoints), [] without them."""
        ri = getattr(self, 'recordingInterface', None)
        return ri.manual_waypoints() if ri is not None and hasattr(ri, 'manual_waypoints') else []

    def _prepare_next_cell(self, planner, scan, robot, done, why, where="", exclude=()):
        """
        In the planning thread (CruisePlanner.switch_job, or _on_no_path), on the fresh scan of
        the cycle: the cell done is marked (done None: the cell is left because unreachable
        now, not marked), the next one chosen (cell_rules, not in exclude; only if
        travel.graphnav_waypoint says cruise), its goal and the path; the planner goes on towards it, keeping the edge being
        walked. Returns the 'switch' of the plan: next = (row, col), goal and the path ids, or
        next None and the reason.
        """
        t0 = time.perf_counter()
        env, prm, gm = self.env, self.prm_graph, self.global_map
        if done is not None:
            env.mark_cell_visited(*done)
        info = dict(kind='cell', done=done, why=why, where=where, next=None)
        rules = getattr(env, '_cell_rules', None)
        _seg, prev_id, next_id = planner.robot_edge(robot)
        # Point goals (frontier, serpentine): chosen from the node the robot walks to (the end of the edge being
        # walked), where the path to the new goal starts too (_goal_with_path from next_id), so
        # the choice and the path agree: the costs and FRONTIER_MIN_DIST_M are the path's.
        # Chosen from the robot, a goal just beyond that node with no edge from it (closer than
        # the shortest edge) or behind the robot got a path to the node, back and to the goal:
        # Isaac 30-11 11:41, boscaglia, three times minutes turning on the spot on the goal.
        start = (next_id if getattr(env, 'goal_mode', 'cells') in POINT_GOAL_MODES
                 and next_id != edge_evaluation.TEMP_NODE and next_id in prm.nodes else None)
        kw = dict(start_node=start) if start is not None else {}
        choice = (rules.choose((robot[0], robot[1]), gm, self.sampler, exclude=exclude, **kw)
                  if rules is not None else None)
        if choice is None:
            info['reason'] = "no other candidate cell"
            return info
        info['choice'] = choice
        wp, how = travel.graphnav_waypoint((robot[0], robot[1]), choice, self._waypoints())
        if wp is not None:
            info['reason'] = f"next cell ({choice.row},{choice.col}): {how}"
            return info
        prm.clear_penalties_for_attempt()
        ids, gid, tx, ty = self._goal_with_path(choice.row, choice.col, scan, robot, next_id, [])
        if ids is None:
            info['reason'] = f"no goal with a path in the next cell ({choice.row},{choice.col})"
            return info
        self._planner_to(planner, prev_id, next_id, ids, gid, (choice.row, choice.col))
        info.update(next=(choice.row, choice.col), goal=(tx, ty), goal_id=gid, ids=list(ids),
                    n_nodes=len(ids), prep_s=time.perf_counter() - t0)
        return info

    def _on_no_path(self, planner, scan, robot, prev_id, next_id, why=None):
        """
        In the planning thread (CruisePlanner.no_path_job): no path from the node the robot
        walks to towards the goal, or (why) no way on for the main thread (block_request). If
        from there the graph goes on (the goal is the problem,
        not the robot): the goal is excluded for the mission and another one chosen in the cell
        (up to MAX_BLOCK_REPLANS per cell); with none, the cell is unreachable now and the
        next one is chosen (_prepare_next_cell; the cell is not marked done nor failed).
        Returns the 'switch' of the plan: kind 'goal' or 'cell' with the new path ids, or kind
        'end' with the reason (the cruise ends).
        """
        t0 = time.perf_counter()
        env, prm = self.env, self.prm_graph
        row, col = planner.target_cell
        prm.set_robot_node(next_id, 0.0)
        n_free = prm.reachable_count(next_id, P.REPLAN_FAIL_ROBOT_FREE_NODES)
        if n_free < P.REPLAN_FAIL_ROBOT_FREE_NODES:
            planner.no_path_job = None
            return dict(kind='end', reason=(f"no path from node {next_id}, and from there the graph reaches only "
                                            f"{n_free} nodes: the robot is shut in, not the goal"))
        gx, gy = prm.get_node_position(planner.goal_id)
        if why is not None and "rotation not clear" in why:
            # The robot cannot turn where it is: a fact of this place, not of the goal. The goal is
            # left for this attempt only (tried_goals), not excluded for the mission.
            print(f"[TARGET] Goal ({gx:.2f}, {gy:.2f}) of cell ({row},{col}) left for this attempt "
                  f"(not excluded for the mission: the rotation is not clear where the robot is).")
        else:
            goal_choice._refuse_goal(env, row, col, gx, gy, why or "no path in the updated graph")
        planner.tried_goals.append((float(gx), float(gy)))
        MISSION_STATS['replan_fail_repicks'] = MISSION_STATS.get('replan_fail_repicks', 0) + 1
        if planner.repicks < P.MAX_BLOCK_REPLANS:
            planner.repicks += 1
            ids, gid, tx, ty = self._goal_with_path(row, col, scan, robot, next_id, planner.tried_goals)
            if ids is not None:
                self._planner_to(planner, prev_id, next_id, ids, gid, (row, col))
                return dict(kind='goal', cell=(row, col), goal=(tx, ty), goal_id=gid, ids=list(ids),
                            n_nodes=len(ids), prep_s=time.perf_counter() - t0)
        if self._can_switch():
            info = self._prepare_next_cell(planner, scan, robot, done=None,
                                           why=f"no goal with a path in cell ({row},{col})",
                                           exclude={(row, col)})
            info['left'] = (row, col)
            if info.get('next') is not None:
                return info
            planner.no_path_job = None
            return dict(kind='end', left=(row, col),
                        reason=f"no goal with a path in cell ({row},{col}) and {info.get('reason')}")
        planner.no_path_job = None
        return dict(kind='end', left=(row, col), reason=f"no goal with a path in cell ({row},{col})")

    def _apply_switch(self, sw):
        """Main thread, a plan with what the planning thread prepared (see _prepare_next_cell,
        _on_no_path): kind 'goal' -- a new goal in the same cell; kind 'cell' -- the next cell
        (with done: the GraphNav waypoint of the cell done, exploration env._on_chained_visit;
        with left: the cell left because unreachable now, recorded for the mission in
        env._cells_left_unreachable). The attempt now on the new goal / cell, the log."""
        self.target_x, self.target_y = sw['goal']
        self.goal_id = sw['goal_id']
        self.env._last_attempt_goal = sw['goal']
        if sw['kind'] == 'goal':
            self.goal_repicks += 1
            MISSION_STATS['cruise_goal_repicks'] = MISSION_STATS.get('cruise_goal_repicks', 0) + 1
            print(f"[CRUISE] New goal ({sw['goal'][0]:.2f}, {sw['goal'][1]:.2f}) in cell ({sw['cell'][0]},"
                  f"{sw['cell'][1]}) chosen while walking (the previous one has no path any more): "
                  f"{sw['n_nodes']} nodes, prepared in the planning thread in {sw['prep_s']:.2f} s.")
            return
        done, nxt = sw.get('done'), sw['next']
        if done is not None:
            # The GraphNav waypoint of the cell done (a call to the robot, ~0.8 s) is made after
            # the first command towards the next cell (_visit_after_send), so the robot does not
            # finish the old command and stop meanwhile.
            cb = getattr(self.env, '_on_chained_visit', None)
            if cb is not None:
                self._pending_visit = functools.partial(cb, done[0], done[1])
            what = f"Cell ({done[0]},{done[1]}) done while walking ({sw['why']})"
        else:
            left = sw['left']
            self.env._cells_left_unreachable = getattr(self.env, '_cells_left_unreachable', []) + [left]
            what = f"Cell ({left[0]},{left[1]}) left while walking ({sw['why']}: not failed, unreachable now)"
        self.target_row, self.target_col = nxt
        self.tried_goals, self.goal_repicks = [], 0
        self.env._chain_choice = sw['choice']
        MISSION_STATS['cruise_switches'] = MISSION_STATS.get('cruise_switches', 0) + 1
        HANDOFF.mark("next cell prepared")
        print(f"[CRUISE] {what}: next cell ({nxt[0]},{nxt[1]}), goal ({sw['goal'][0]:.2f}, {sw['goal'][1]:.2f}), "
              f"{sw['n_nodes']} nodes, prepared in the planning thread in {sw['prep_s']:.2f} s.")

    def _visit_after_send(self):
        """The waypoint of the cell done (see _apply_switch), once the robot walks towards the
        next cell. The cell is marked visited there too."""
        job, self._pending_visit = getattr(self, '_pending_visit', None), None
        if job is not None:
            # The waypoint is recorded where the robot is now (create_default_waypoint).
            x, y, _, _ = connection.getPosition(self.robot_state_client)
            job(x, y)
            HANDOFF.mark("waypoint of the cell done, while walking")

    def _seen_cell(self):
        """(env, row, col) of the target cell for the planner's 'cell_seen'."""
        return (self.env, self.target_row, self.target_col)

    @staticmethod
    def _cruise_finish_command(pc):
        """At the goal the last centimetres are still being walked: wait for the command to end
        (at most CRUISE_ARRIVAL_WAIT_S), so the next scan is made with the robot standing."""
        t_end = time.time() + CRUISE_ARRIVAL_WAIT_S
        while time.time() < t_end:
            if pc.poll()['status'] not in ('moving', 'near_goal', 'comm_error'):
                return
            time.sleep(CRUISE_POLL_S)
        pc.stop("arrival at the goal: the command did not end in time")

    @staticmethod
    def _cruise_settle(pc):
        """After a stop at 0.3 m/s the robot still slides a few centimetres: wait until it
        stands (less than 1 cm and 1 deg in 0.1 s), at most CRUISE_SETTLE_S: a move started from
        a pose still moving begins off its line."""
        t_end = time.time() + CRUISE_SETTLE_S
        try:
            prev = pc.pose()
            while time.time() < t_end:
                time.sleep(0.1)
                now = pc.pose()
                if (np.hypot(now[0] - prev[0], now[1] - prev[1]) < 0.01
                        and abs(np.degrees(np.arctan2(np.sin(now[2] - prev[2]), np.cos(now[2] - prev[2])))) < 1.0):
                    return
                prev = now
        except ROBOT_ERRORS as e:
            print(f"[CRUISE] Pose not readable while waiting for the robot to stand: {describe(e)}")

    def _stop_on_edge(self, planner, x, y):
        """The robot node after a cruise: an end of the edge it is on, not the nearest node. The
        node ahead if the edge is still in the graph (or the robot is on it), otherwise the node
        it came from, since the part just walked is free. The nearest node could be behind or
        beside the robot, with a first stretch robot -> node that is not an edge."""
        k = min(planner._seg, max(len(planner.path_ids) - 2, 0))
        prev_id = planner.path_ids[k]
        next_id = planner.path_ids[min(k + 1, len(planner.path_ids) - 1)]
        prm = self.prm_graph
        nx, ny = prm.get_node_position(next_id)
        on_next = float(np.hypot(nx - x, ny - y)) <= roadmap.ANCHOR_ON_NODE_M
        if prev_id == next_id or on_next or planning_cycle._edge_in_graph(prm, prev_id, next_id):
            nid, why = next_id, "the node ahead"
        else:
            nid, why = prev_id, "the node it came from (the edge ahead is out of the graph)"
        self.robot_node_id = nid
        prm.set_robot_node(nid, 0.0)
        px, py = prm.get_node_position(nid)
        print(f"[NODE] stop (cruise): on edge {prev_id}->{next_id}, robot node {nid} ({why}) at "
              f"({px:.2f}, {py:.2f}), {float(np.hypot(px - x, py - y)):.2f} m from ({x:.2f}, {y:.2f})")

    def _after_cruise(self, planner, track, t0, reason, n_plans, n_sends, pc, handoff=False):
        """The graph and maps are the main thread's again: track for the retreat, robot node
        where the robot is, path from there, breadcrumb."""
        duration = time.time() - t0
        x, y, _, _ = connection.getPosition(self.robot_state_client)
        track = track + [(x, y)]
        if not hasattr(self.env, '_traveled_arcs'):
            self.env._traveled_arcs = []
        for (ax, ay), (bx, by) in zip(track, track[1:]):
            if np.hypot(bx - ax, by - ay) > 0.05:
                self.env._traveled_arcs.append((ax, ay, bx, by))
        if planner.last_scan is not None:
            self.scan, self.snap = planner.last_scan, planner.last_snap
        remainder = planner.path_ids[min(planner._seg + 1, len(planner.path_ids) - 1):]
        self._stop_on_edge(planner, x, y)
        ids = self.prm_graph.find_path_dijkstra(self.robot_node_id, self.goal_id)
        if ids is None:
            ids = [self.robot_node_id] + [n for n in remainder if n != self.robot_node_id]
        self._use_path(ids)
        if not handoff:   # with the hand-off the next attempt drops one at its start
            map_recording.graphnav_drop_breadcrumb(self.env, self.recordingInterface, self.robot_state_client,
                                                   self.robot_node_id, self.target_row, self.target_col)

        walked = pc.travelled
        timing_add('motion', duration)
        for k, v in (('cruises', 1), ('cruise_s', duration), ('cruise_m', walked), ('cruise_cycles', planner.cycles),
                     ('cruise_plans', n_plans), ('cruise_sends', n_sends),
                     ('cruise_replans', planner.replans)):
            MISSION_STATS[k] = MISSION_STATS.get(k, 0) + v
        MISSION_STATS['cruise_max_dev_cm'] = max(MISSION_STATS.get('cruise_max_dev_cm', 0.0),
                                                 round(100 * pc.max_deviation, 1))
        exits = MISSION_STATS.setdefault('cruise_exits', {})
        # Grouped by reason: the numbers out ("ends 0.06 m ahead", "0.59 m from the goal").
        key = re.sub(r"\d+(\.\d+)?", "#", (reason or '?').split(' (')[0].split(':')[0])
        exits[key] = exits.get(key, 0) + 1
        print(f"[CRUISE] End: {reason}. {walked:.2f} m in {duration:.1f} s "
              f"({walked / max(duration, 1e-6):.2f} m/s), {n_plans} plans ({planner.cycles} cycles, "
              f"{planner.replans} path changes), {n_sends} sends, at most {100 * pc.max_deviation:.1f} cm "
              f"from the line. Robot at ({x:.2f}, {y:.2f}), node {self.robot_node_id}, "
              f"{len(self.path_waypoints)} nodes to the goal.")
        times = planner.timing_summary()
        if times:
            print(f"[CRUISE] Cycle times (median, s): {times}")
        for k, v in planner.phase_s.items():
            st = MISSION_STATS.setdefault('cruise_phase_s', {}).setdefault(k, [0.0, 0])
            st[0] += float(sum(v)); st[1] += len(v)
        g = MISSION_STATS.setdefault('cruise_grid_dt', [0.0, 0, 0])     # sum of the new, new, repeated
        new = [d for d in planner.grid_dt if d > 1e-6]
        g[0] += float(sum(new)); g[1] += len(new); g[2] += len(planner.grid_dt) - len(new)
        return CONTINUE
