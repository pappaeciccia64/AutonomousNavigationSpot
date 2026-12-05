"""One attempt on a goal point: GoalAttempt, the cruise towards it."""
import numpy as np

from spot_explorer import config as P
from spot_explorer.robot import motion
from spot_explorer.robot import connection

from spot_explorer.records import HANDOFF, MISSION_STATS, stat_add
from spot_explorer.mission import recovery
from spot_explorer.mission import attempt_common
from spot_explorer.mission.attempt_common import CONTINUE, STOP, FAILED, battery_return_due
from spot_explorer.mission.attempt_scan import ScanSteps
from spot_explorer.mission import attempt_cruise
from spot_explorer.mission.attempt_cruise import CruiseSteps
from spot_explorer import missionLog as ML

# A cruise that ends for an exception (no new plan, a command that ends badly) is followed by a
# new one from where the robot is; this many in a row without progress towards the goal
# (attempt_cruise.CRUISE_PROGRESS_M closer, an arrival, a hand-off) end the attempt.
MAX_CRUISE_RESTARTS = 3


# =========================================================================
# One attempt on a goal (GoalAttempt)
# =========================================================================



class GoalAttempt(ScanSteps, CruiseSteps):
    """Go to the goal point goal_xy from the robot's current position, in cruise. True if the robot ends within GOAL_REACHED_TOLERANCE_M of the goal, or
    the goal is done while walking (hand-off: arrived or nothing left to see there).

    mobility_kwargs: optional dict forcing the gait (locomotion_hint, ground_mu_hint,
        swing_height) for the whole attempt (attempt_cruise._cruise_gait). Empty = gait chosen
        by the plans from the terrain ahead.

    How it is made. The start is the first cycle of the planning thread (attempt_cruise:
    _start_in_thread -- _local_data_into_graph, _goal_and_path, _reset_counters),
    then the cruise (attempt_cruise._cruise): the planning thread plans, the main thread sends
    the confirmed stretch; the goal changes while walking. A cruise that ends for an
    exception is followed by a new one from where the robot is (MAX_CRUISE_RESTARTS in a row
    without progress); a fall, blocked on the spot, no progress towards the goal and low battery
    end the attempt.

    Files: the start and the outcome here; the scan into the graph, the goal and the first path
    in attempt_scan.py (ScanSteps); the cruise in attempt_cruise.py (CruiseSteps), its
    planning cycle in planning_cycle.py. Outcomes and battery checks in attempt_common.py.
    """

    def __init__(self, local_grid, global_grid, robot_state_client, command_client,
                 env, goal_xy, prm_graph, mission_folder=None,
                 iteration=0,
                 recordingInterface=None, verification_tracker=None, mobility_kwargs=None):
        self.local_grid = local_grid
        self.global_grid = global_grid
        self.robot_state_client = robot_state_client
        self.command_client = command_client
        self.env = env
        self.target_x, self.target_y = (float(v) for v in goal_xy)   # changed by the hand-offs
        self.prm_graph = prm_graph
        self.mission_folder = mission_folder
        self.iteration = iteration
        self.recordingInterface = recordingInterface
        self.verification_tracker = verification_tracker
        self.mobility_kwargs = mobility_kwargs
        # State of the attempt, written by its steps (attempt_cruise, attempt_scan).
        self.loop_iter = 0
        self._handoff = False
        self._block_chain = None            # (x, y, blocks) with the robot still (_block_goal)
        self._pending_visit = None          # the GraphNav waypoint of the goal done, after the next send
        self.cruise_end_reason = None       # why the last cruise ended
        self.cruise_progressed = False      # the last cruise got closer to its goal (or arrived)
        self.start_failure_reason = None    # why the start in the planning thread failed

    def run(self):
        """True if the goal is reached or done while walking (see _finish)."""
        self._handoff = False
        HANDOFF.mark("choice of the next goal")
        HANDOFF.start("attempt start (robot standing) -> first command", restart=False)
        try:
            # The attempt start is the first cycle of the planning thread: the main thread
            # only gets up if fallen and starts the planner (attempt_cruise._start_in_thread).
            self._prepare_for_thread()
            started = None
            for k in range(attempt_cruise.START_TRIES):
                self.loop_iter = 1
                started = self._cruise_from_start()
                if started is not None or self.path_waypoints:
                    break
                ML.goal_attempt_no_path_from_thread(k)
            # A cruise that ended for an exception (not arrived, no hand-off, no block that
            # leaves the goal): the attempt goes on with a new cruise from where the robot is,
            # the start in the planning thread again. A fall (the robot gets up and backs
            # away), blocked on the spot, no progress towards the goal, low battery, or
            # MAX_CRUISE_RESTARTS in a row without progress: the attempt ends.
            restarts = 0
            while started is CONTINUE:
                why = self.cruise_end_reason or "the cruise ended"
                if why.startswith('fall'):
                    # The robot gets up, backs away along the way it came, and the attempt
                    # ends (a failure of the goal).
                    motion.check_and_recover_fall(self.robot_state_client, self.command_client,
                                                  self.global_grid.global_occupancy_map, "during the cruise")
                    recovery.retreat_along_traveled_path(self.env, self.robot_state_client, self.command_client,
                                                         mobility_kwargs=self.mobility_kwargs)
                    self.env.state.attempt_fail_why = f"fall during the cruise ({why})"
                    return False
                if why.startswith(attempt_cruise.BLOCKED_ON_SPOT):
                    # Every goal needs a way the robot cannot take from where it stands: a new
                    # cruise from here would find the same.
                    self.env.state.attempt_fail_why = f"cruise ended {why}"
                    ML.goal_attempt_failed(self)
                    return False
                if why.startswith(attempt_cruise.NO_PROGRESS):
                    # The cruise replanned all along: a new one from here would do the same.
                    self.env.state.attempt_fail_why = f"cruise ended: {why}"
                    ML.goal_attempt_failed(self)
                    return False
                if battery_return_due():
                    ML.goal_attempt_battery(self)
                    return False
                # Counted in a row without progress: a cruise that got closer to its goal,
                # arrived or handed off starts the count again.
                restarts = 1 if self.cruise_progressed else restarts + 1
                if restarts > MAX_CRUISE_RESTARTS:
                    self.env.state.attempt_fail_why = (f"{MAX_CRUISE_RESTARTS} cruises in a row ended early "
                                                  f"without progress (the last: {why})")
                    ML.goal_attempt_failed(self)
                    return False
                stat_add('cruise_restarts')
                ML.goal_attempt_cruise_ended_new_cruise(why, restarts, MAX_CRUISE_RESTARTS)
                self._prepare_for_thread()
                self.loop_iter = 1
                started = self._cruise_from_start()
            if started is FAILED:
                return False
            if started is STOP:
                return self._finish()
            if started is None and not self.path_waypoints:
                # Not "unreachable now": that is a fact of the graph, this may be a slow or
                # stuck computer. A failure of the goal, with its cause.
                self.loop_iter = 0
                why = self.start_failure_reason or "the planning thread gave no path"
                self.env.state.attempt_fail_why = f"start in the planning thread failed: {why}"
                MISSION_STATS.setdefault('start_failures', []).append(
                    dict(goal=[self.target_x, self.target_y], reason=why))
                ML.goal_attempt_no_start_from_thread(self, why)
                return False
            if started is None:
                # The first plan did not allow to start, and no other goal did in time
                # (attempt_cruise._first_plan: a block at once): the goal fails.
                self.env.state.attempt_fail_why = (f"no start in cruise: "
                                              f"{self.start_failure_reason or 'no plan'}")
                ML.goal_attempt_failed(self)
                return False
            return self._finish()
        finally:
            # A successful hand-off leaves the robot walking (see the hand-off in attempt_cruise), and
            # so does an attempt that failed before its loop: only computations, no command, so
            # there is no reason to stop the robot.
            if not self._handoff and self.loop_iter > 0:
                attempt_cruise.stop_if_moving(self.env, "end of the attempt")

    def _prepare_for_thread(self):
        """Attempt start in the planning thread: what stays in the main thread before the planner starts -- get up if
        fallen (and leave the spot of the fall), global maps created if this is the first attempt."""
        self.mobility_kwargs = self.mobility_kwargs or {}
        ML.goal_attempt_start(self)
        if motion.check_and_recover_fall(self.robot_state_client, self.command_client,
                                         self.global_grid.global_occupancy_map, "at the start of the attempt") is not None:
            recovery.retreat_along_traveled_path(self.env, self.robot_state_client, self.command_client,
                                                 mobility_kwargs=self.mobility_kwargs)
        self._ensure_global_maps()
        self.path_waypoints = []

    def _reset_counters(self):
        """Counters and memories of the attempt, before the first command."""
        self.loop_iter = 0
        self.cruise_stalls = 0       # consecutive cruises that did not walk (MAX_CRUISE_STALLS)
        self.tried_goals = []        # goal points already tried and found unreachable

    def _waypoints_from_ids(self, ids):
        """[(node_id, x, y), ...] without the first node (the robot position)."""
        out = []
        for nid in ids[1:]:
            nx, ny = self.prm_graph.nodes[nid]
            out.append((nid, nx, ny))
        return out

    def _use_path(self, ids):
        """The path becomes ids (from the robot node on)."""
        self.path_waypoints = self._waypoints_from_ids(ids)
        self.full_path_coords = [self.prm_graph.nodes[nid] for nid in ids]

    def _finish(self):
        """After the loop: True after a hand-off (the goal done while walking), or with the robot
        within GOAL_REACHED_TOLERANCE_M of the goal."""
        if self.verification_tracker is not None:
            self.verification_tracker.clear_path()

        # Final check of the position at the end of the path
        self.robot_x, self.robot_y, _, _ = connection.getPosition(self.robot_state_client)
        if self._handoff:
            return True
        return bool(np.hypot(self.robot_x - self.target_x, self.robot_y - self.target_y) <= P.GOAL_REACHED_TOLERANCE_M)


def attempt_goal_from_position(local_grid, global_grid, robot_state_client, command_client,
                               env, goal_xy, prm_graph, mission_folder=None, iteration=0,
                               recordingInterface=None, verification_tracker=None, mobility_kwargs=None):
    """One attempt on the goal point goal_xy: see GoalAttempt."""
    return GoalAttempt(local_grid, global_grid, robot_state_client, command_client,
                       env, goal_xy, prm_graph, mission_folder,
                       iteration, recordingInterface, verification_tracker,
                       mobility_kwargs).run()
