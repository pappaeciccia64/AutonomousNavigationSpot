"""What every mission shares, whatever the goal source: the loop over the goals, the attempt, the
GraphNav trips, coverage and progress, the final scan (Mission). The goal sources are its
subclasses: frontier.FrontierMission and serpentine.SerpentineMission (make_rules, intro)."""
import os
import time

import numpy as np

from spot_explorer import config as P
from spot_explorer import missionLog as ML
from spot_explorer.graphnav import map_shortcuts, navigation
from spot_explorer.mission import attempt_common, attempt_cruise, goal_attempt, planning_cycle, travel
from spot_explorer.perception import global_maps
from spot_explorer.records import HANDOFF, MISSION_STATS, append_csv, stat_add, save_visualization_bundle
from spot_explorer.robot import connection, motion
from spot_explorer.robot.errors import optional

# [COVERAGE] (see Mission._log_coverage): a line every COVERAGE_STEP of the mission area seen;
# the time left is estimated to COVERAGE_TARGET (the area never fully seen: behind walls, in
# obstacles).
COVERAGE_STEP = 0.05
COVERAGE_TARGET = 0.95
# The loop over the goals (Mission._explore_goals), for both goal sources.
GOALS_END_SEEN = 0.97          # mission area seen: the exploration ends
GOALS_MAX_FAILURES = 6         # failed goals in a row: the exploration ends
GOAL_REFUSED_RADIUS_M = 0.6    # around a goal that failed, no goal for the rest of the mission


class Mission:
    """The mission after start-up (see run.py): the loop over the goals of a goal source
    (explore), the attempt on a goal (_go: cruise from here or GraphNav first,
    travel.graphnav_waypoint), the goal visited, coverage and progress, the final scan. A goal
    source is a subclass: TAG, STAT, GOAL_MODE, NONE_LEFT, make_rules() (its rules, with
    choose/refuse/done) and intro() (its first log line)."""
    TAG = STAT = GOAL_MODE = NONE_LEFT = None

    def __init__(self, robot_state_client, command_client, recordingInterface, local_grid,
                 global_grid, env, prm, verification_tracker, mission_folder):
        self.robot_state_client = robot_state_client
        self.command_client = command_client
        self.recordingInterface = recordingInterface
        self.local_grid = local_grid
        self.global_grid = global_grid
        self.env = env
        self.prm = prm
        self.verification_tracker = verification_tracker
        self.mission_folder = mission_folder
        self.visualization_counter = 0   # running number of the saved images
        # Progress (see _log_progress): start instant, goals done, goals done at the last printed
        # line, points of the mission rectangle for the seen area.
        self._t0 = None
        self.rules = None           # the rules of the goal source (make_rules, _explore_goals)
        self._goals_done = 0
        self._goals_logged = None
        self._area_points = None
        self._coverage = []                   # (minutes, area seen) of every [COVERAGE] line

    # --- The loop over the goals ---------------------------------------------------------------

    def make_rules(self):
        raise NotImplementedError

    def intro(self):
        raise NotImplementedError

    def explore(self):
        self.env.goal_mode = self.GOAL_MODE
        ML.goal_source_intro(self.TAG, self.intro())
        self._explore_goals()

    def _explore_goals(self):
        """Goal after goal from the rules (choose), each one an attempt (_go); in cruise the robot
        may go on through more goals (env.state.chain_choice). End: low battery, the area seen
        above GOALS_END_SEEN, no goal left (NONE_LEFT), GOALS_MAX_FAILURES failed in a row."""
        rules = self.rules = self.make_rules()
        self.env.state.goal_rules = rules        # in cruise: the next goal while walking
        self.env.state.on_chained_visit = self._on_visited
        self._t0 = time.time()
        failures, why_end = 0, None
        self._first_scan()
        while True:
            self._log_progress()
            if attempt_common.battery_return_due():
                why_end = "low battery"
                break
            seen = self._seen_area_pct()
            if seen is not None and seen >= GOALS_END_SEEN:
                why_end = f"area seen {100 * seen:.0f}% (threshold {100 * GOALS_END_SEEN:.0f}%)"
                break
            x, y, _, _ = connection.getPosition(self.robot_state_client)
            choice = rules.choose((x, y), self.global_grid.global_occupancy_map)
            if choice is None:
                why_end = self.NONE_LEFT
                break
            self.env.state.chain_choice = None
            self.env.state.attempt_fail_why = None
            ok = self._go(choice)
            # In cruise the robot may have gone on through other goals: the last one.
            last = self.env.state.chain_choice or choice
            gx, gy = last.node_xy
            x, y, _, _ = connection.getPosition(self.robot_state_client)
            if ok or float(np.hypot(x - gx, y - gy)) <= P.GOAL_REACHED_TOLERANCE_M:
                failures = 0
                self._on_visited((gx, gy), x, y)
            else:
                failures += 1
                rules.refuse(gx, gy)
                stat_add(f'{self.STAT}_goals_failed')
                ML.goal_not_reached(self.TAG, gx, gy, self.env.state.attempt_fail_why,
                                    GOAL_REFUSED_RADIUS_M, failures)
                if failures >= GOALS_MAX_FAILURES:
                    why_end = f"{failures} goals failed in a row"
                    break
        attempt_cruise.stop_if_moving(self.env, "end of the exploration")
        MISSION_STATS[f'{self.STAT}_end'] = why_end
        ML.goals_end_exploration(self.TAG, self.STAT, why_end)
        self._log_progress(final=True)

    def _first_scan(self):
        """No global map or no edge yet (start of the mission): one attempt with the goal on the
        robot itself -- the first scan, the global maps and the edges are made by the attempt,
        then it ends at once (arrived)."""
        if self.global_grid.global_occupancy_map is not None and any(self.prm.edges.values()):
            return
        x, y, _, _ = connection.getPosition(self.robot_state_client)
        ML.goals_first_scan(self.TAG)
        self._attempt(travel.Choice(0.0, None, (float(x), float(y))))

    # --- Shared pieces -----------------------------------------------------------------------

    def _attempt(self, choice):
        """One attempt on the goal of choice (travel.Choice) from the current position."""
        check = goal_attempt.GoalAttempt(
            self.local_grid, self.global_grid, self.robot_state_client, self.command_client,
            self.env, choice.node_xy, self.prm, self.mission_folder,
            self.visualization_counter, self.recordingInterface, self.verification_tracker).run()
        HANDOFF.mark("end of the attempt")
        self.visualization_counter += 1
        return check

    def _on_visited(self, goal_xy, x, y):
        """The goal at goal_xy done with the robot at (x, y): a GraphNav waypoint where the robot
        is, if it is within GOAL_WAYPOINT_RADIUS_M of the goal (a goal seen from afar, at the
        attempt start or in cruise, gets no waypoint of its own). Also for the goals done in
        cruise (env.state.on_chained_visit), called once the robot walks towards the next goal."""
        d = float(np.hypot(x - goal_xy[0], y - goal_xy[1]))
        if d <= P.GOAL_WAYPOINT_RADIUS_M:
            self.recordingInterface.create_default_waypoint()
        else:
            ML.exploration_goal_seen_from_afar(goal_xy[0], goal_xy[1], d)
        self._goals_done += 1
        if self.rules is not None:
            self.rules.done(*goal_xy)
        HANDOFF.mark("waypoint of the goal done")
        # Goals done while walking: the progress and coverage lines without waiting for the end
        # of the attempt (log lines only: the map may be in the middle of an update by the
        # planning thread).
        if self._t0 is not None:
            with optional("[PROGRESS] progress line while walking"):
                self._log_progress()

    def _go(self, choice):
        """The attempt on choice, in cruise from here or after GraphNav to a waypoint: the one
        decision of travel.graphnav_waypoint (the same as the next goal prepared in cruise).
        True/False as the attempt, None if GraphNav did not get there, 'fall'."""
        x, y, _, _ = connection.getPosition(self.robot_state_client)
        wp, how = travel.graphnav_waypoint((x, y), choice, self.recordingInterface.manual_waypoints())
        ML.travel_decision(choice.node_xy[0], choice.node_xy[1], how)
        if wp is None:
            return self._attempt(choice)
        stat_add('graphnav_trips')
        attempt_cruise.stop_if_moving(self.env, "far goal: GraphNav")
        res = self._graphnav_to(wp, f"to {wp['name']} for the goal ({choice.node_xy[0]:.2f}, {choice.node_xy[1]:.2f})",
                                tuple(float(v) for v in choice.node_xy))
        if res != 'ok':
            return 'fall' if res == 'fall' else None
        if attempt_common.battery_return_due("after the GraphNav move"):
            return None
        return self._attempt(choice)

    def _graphnav_to(self, wp, label, face_xy):
        """GraphNav trip to the waypoint wp (data of map_recording), with our shortcuts first:
        'ok', 'fail' (it did not get there) or 'fall' (it fell and got up)."""
        x, y, _, _ = connection.getPosition(self.robot_state_client)
        map_shortcuts.graphnav_add_shortcuts(self.recordingInterface, "before the GraphNav trip to a goal",
                                             map_edges=True, target_wp_id=wp['id'], robot_xy=(x, y))
        HANDOFF.report("GraphNav trip")
        self.recordingInterface.stop_recording()
        ok = navigation.graphnav_navigate_to(self.recordingInterface, wp['id'], self.robot_state_client,
                                             self.command_client, label, face_xy=face_xy)
        # GraphNav does not record the legs travelled: the old ones no longer describe the way
        # the robot came, the retreat must not use them.
        self.env.state.traveled_arcs = []
        fell = motion.check_and_recover_fall(self.robot_state_client, self.command_client,
                                             self.global_grid.global_occupancy_map,
                                             "during the move with GraphNav") is not None
        self.recordingInterface.start_recording()
        if fell:
            ML.exploration_fall_got_up_after_move()
            return 'fall'
        return 'ok' if ok else 'fail'

    def _seen_area_pct(self):
        """Fraction of the mission rectangle already observed (free or obstacle) in the global
        map, on points every 0.1 m. None if there is no map yet."""
        gm = self.global_grid.global_occupancy_map
        if gm is None:
            return None
        if self._area_points is None:
            env = self.env
            ax, ay = (v.ravel() for v in np.meshgrid(np.arange(env.x0 + 0.05, env.x1, 0.1),
                                                     np.arange(env.y0 + 0.05, env.y1, 0.1)))
            self._area_points = np.c_[env.to_world(ax, ay)]
        pts = self._area_points
        return float(np.count_nonzero(gm.seen_many(pts[:, 0], pts[:, 1], P.SEEN_RANGE_M))) / len(pts)

    def _log_coverage(self, area, minutes, final=False):
        """[COVERAGE] line and coverage.csv: the area of the mission seen, every time it grows by
        COVERAGE_STEP and at the end, with the growth since the last line and since the start
        and the time to COVERAGE_TARGET at the mean rate so far."""
        if area is None:
            return
        last = self._coverage[-1] if self._coverage else None
        if not final and last is not None and area - last[1] < COVERAGE_STEP:
            return
        first = self._coverage[0] if self._coverage else (minutes, area)
        self._coverage.append((minutes, area))
        gain, span = area - first[1], minutes - first[0]
        rate = gain / span if span > 0 else None                  # fraction per minute
        parts = []
        if last is not None:
            parts.append(f"+{100 * (area - last[1]):.0f} points in {minutes - last[0]:.1f} min")
        if span > 0:
            parts.append(f"since the start +{100 * gain:.0f} in {span:.1f} min")
        if not final and rate and area < COVERAGE_TARGET:
            eta = (COVERAGE_TARGET - area) / rate
            parts.append(f"~{eta:.1f} min to {100 * COVERAGE_TARGET:.0f}%" if eta < 10
                         else f"~{eta:.0f} min to {100 * COVERAGE_TARGET:.0f}%")
        ML.exploration_coverage(final, area, parts)
        append_csv("coverage.csv", ['time', 'minutes', 'seen_pct', 'goals_done'],
                   [(time.time(), minutes, 100 * area, self._goals_done)])

    def _log_progress(self, final=False):
        """
        Where the mission stands: a [PROGRESS] line when a goal is done, and one at the end.
        Goals done, mission area already seen in the global map, time, battery. Log and
        MISSION_STATS['progress'] only (report, mission_summary.json): no decision depends on it.
        """
        area = None
        with optional("[PROGRESS] area seen"):
            area = self._seen_area_pct()
        minutes = (time.time() - self._t0) / 60.0 if self._t0 is not None else 0.0
        self._log_coverage(area, minutes, final=final)
        if not final and self._goals_done == self._goals_logged:
            return
        self._goals_logged = self._goals_done
        # The last charge read by the battery monitor (battery.py), without an extra reading.
        battery = MISSION_STATS.get('battery_last_pct')
        area_txt = f"area seen {100.0 * area:.0f}%" if area is not None else "area seen ?"
        bat_txt = f"battery {battery:.0f}%" if battery is not None else "battery ?"
        time_txt = f"{minutes:.1f} min of exploration" if final else f"{minutes:.1f} min elapsed"
        ML.exploration_progress(final, self._goals_done, area_txt, time_txt, bat_txt)
        MISSION_STATS['progress'] = {
            'goals_done': self._goals_done,
            'seen_area': None if area is None else round(100.0 * area, 1),
            'minutes': round(minutes, 1), 'battery': battery, 'final': bool(final),
            'coverage': [(round(m, 2), round(100.0 * a, 1)) for m, a in self._coverage]}

    def final_scan(self):
        """The area around the last position, before going back: it goes into the global maps."""
        ML.exploration_final_scan_last_scan_around_robot()
        x, y, _, quat = connection.getPosition(self.robot_state_client)
        yaw = connection.yaw_of(quat)

        scan = self.local_grid.fetch_scan(self.robot_state_client)
        if scan is None:
            ML.exploration_final_scan_careful_local_grid_received()
            return
        # A mission that ended before any attempt has no global maps yet.
        global_maps.ensure_global_maps(self.global_grid, scan.cell_size)
        # Into the maps as every other scan (the free-space map and the obstacle filter included).
        planning_cycle.scan_into_maps(self.local_grid, self.prm, self.global_grid.global_occupancy_map,
                                      self.global_grid.global_terrain_map, scan, (x, y, yaw),
                                      ground_label="scan-final")
        global_maps.save_global_maps(self.global_grid, self.mission_folder, force=True)

        final_save_path = os.path.join(
            self.mission_folder, f"iteration_{self.visualization_counter}_FINAL_SCAN.png"
        ) if self.mission_folder else None

        save_visualization_bundle(
            pts=scan.pts, terrain_real=scan.terrain, obstacle_mask=scan.obstacle_mask,
            robot_x=x, robot_y=y,
            candidates={'rejected': [], 'valid': []},
            chosen_point=None, iteration=self.visualization_counter, env=self.env,
            save_path=final_save_path, prm_graph=self.prm, chosen_path=None,
            cells_obstacle_dist=scan.od, valid_values=scan.valid,
            grad_values=scan.grad, rough_values=scan.rough
        )
        self.visualization_counter += 1
        ML.exploration_final_scan_done_last_scan_global()
