"""What every mission shares, whatever the goal source: the attempt, the GraphNav trips, coverage and
progress, the final scan (Mission; the loops are frontier.FrontierMission and its subclasses)."""
import os
import time
import numpy as np

from spot_explorer.graphnav import map_shortcuts
from spot_explorer.graphnav import navigation
from spot_explorer.robot import motion
from spot_explorer.perception import global_maps
from spot_explorer.mission import attempt_cruise
from spot_explorer.robot import connection
from spot_explorer.robot.errors import optional


from spot_explorer import config as P
from spot_explorer.records import HANDOFF, MISSION_STATS, append_csv, visualize_grid_with_candidates
from spot_explorer.mission import attempt_common, goal_attempt
from spot_explorer.mission import travel
from spot_explorer import missionLog as ML


# =========================================================================
# The mission: what the goal sources share
# =========================================================================


# [COVERAGE] (see Mission._log_coverage): a line every COVERAGE_STEP of the mission area seen;
# the time left is estimated to COVERAGE_TARGET (the area never fully seen: behind walls, in
# obstacles).
COVERAGE_STEP = 0.05
COVERAGE_TARGET = 0.95

class Mission:
    """The pieces of the mission after start-up (see run.py) that every goal source uses: the
    attempt on a goal (_go: cruise from here or GraphNav first, travel.graphnav_waypoint), the
    goal visited, coverage and progress, the final scan. explore() is the goal source's
    (frontier.FrontierMission and its subclasses)."""

    def __init__(self, robot_state_client, command_client, recordingInterface, local_grid,
                 global_grid, env, prm, verification_tracker, mission_folder,
                 mobility_kwargs):
        self.robot_state_client = robot_state_client
        self.command_client = command_client
        self.recordingInterface = recordingInterface
        self.local_grid = local_grid
        self.global_grid = global_grid
        self.env = env
        self.prm = prm
        self.verification_tracker = verification_tracker
        self.mission_folder = mission_folder
        self.mobility_kwargs = mobility_kwargs
        self.visualization_counter = 0   # running number of the saved images
        # Progress (see _log_progress): start instant, goals done, goals done at the last printed
        # line, points of the mission rectangle for the seen area.
        self._t0 = None
        self.rules = None           # the goal source (frontier.FrontierMission._explore_frontier)
        self._attempt_count = 0               # attempts on a goal
        self._goals_done = 0
        self._goals_logged = None
        self._area_points = None
        self._coverage = []                   # (minutes, area seen) of every [COVERAGE] line

    # --- Shared pieces -----------------------------------------------------------------------

    def _attempt(self, choice):
        """One attempt on the goal of choice (travel.Choice) from the current position."""
        check = goal_attempt.attempt_goal_from_position(
            self.local_grid, self.global_grid, self.robot_state_client, self.command_client,
            self.env, choice.node_xy, self.prm, self.mission_folder,
            self.visualization_counter, self.recordingInterface, self.verification_tracker,
            mobility_kwargs=self.mobility_kwargs)
        HANDOFF.mark("end of the attempt")
        self.visualization_counter += 1
        self._attempt_count += 1
        return check

    def _on_visited(self, goal_xy, x, y):
        """The goal at goal_xy done with the robot at (x, y): a GraphNav waypoint where the robot
        is, if it is within GOAL_WAYPOINT_RADIUS_M of the goal (a goal seen from afar, at the
        attempt start or in cruise, gets no waypoint of its own). Also for the goals done in
        cruise (env._on_chained_visit), called once the robot walks towards the next goal."""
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
        if getattr(self, '_t0', None) is not None:
            with optional("[PROGRESS] progress line while walking"):
                self._log_progress()

    def _go(self, choice):
        """The attempt on choice, in cruise from here or after GraphNav to a waypoint: the one
        decision of travel.graphnav_waypoint (the same as the next goal prepared in cruise)."""
        x, y, _, _ = connection.getPosition(self.robot_state_client)
        wp, how = travel.graphnav_waypoint((x, y), choice, self.recordingInterface.manual_waypoints())
        ML.travel_decision(choice.node_xy[0], choice.node_xy[1], how)
        if wp is None:
            return self._attempt(choice)
        MISSION_STATS['graphnav_trips'] = MISSION_STATS.get('graphnav_trips', 0) + 1
        attempt_cruise.stop_if_moving(self.env, "far goal: GraphNav")
        return self._travel_to_choice(choice, wp)

    def _travel_to_choice(self, choice, wp):
        """GraphNav to the waypoint wp (travel.graphnav_waypoint), then the attempt. True/False
        as the attempt, None if GraphNav did not get there, 'fall'."""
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
        recordingInterface = self.recordingInterface
        x_current, y_current, _, _ = connection.getPosition(self.robot_state_client)
        map_shortcuts.graphnav_add_shortcuts(recordingInterface, "before the GraphNav trip to a goal",
                                             map_edges=True, target_wp_id=wp['id'],
                                             robot_xy=(x_current, y_current))
        HANDOFF.report("GraphNav trip")
        recordingInterface.stop_recording()
        ok = navigation.graphnav_navigate_to(recordingInterface, wp['id'], self.robot_state_client,
                                             self.command_client, label, face_xy=face_xy)
        # GraphNav does not record the legs travelled: the old ones no longer describe the way
        # the robot came, the retreat must not use them.
        self.env._traveled_arcs = []
        fell = motion.check_and_recover_fall(self.robot_state_client, self.command_client,
                                             self.global_grid.global_occupancy_map,
                                             "during the move with GraphNav") is not None
        recordingInterface.start_recording()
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
            c, s_ = np.cos(env.origin_yaw), np.sin(env.origin_yaw)
            self._area_points = np.c_[env.origin_x + ax * c - ay * s_, env.origin_y + ax * s_ + ay * c]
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
        x_final, y_final, z_final, quat_final = connection.getPosition(self.robot_state_client)
        final_yaw = connection.yaw_of(quat_final)

        scan = self.local_grid.fetch_scan(self.robot_state_client)
        if scan is None:
            ML.exploration_final_scan_careful_local_grid_received()
            return
        # A mission that ended before any attempt has no global maps yet.
        global_maps.ensure_global_maps(self.global_grid, scan.cell_size)
        self.local_grid.process_scan(scan, x_final, y_final, final_yaw, ground_label="scan-final")
        # The last scan goes into the global maps too, like all the others
        global_maps.fold_scan_into_global_maps(
            self.global_grid.global_occupancy_map, self.global_grid.global_terrain_map, scan.pts,
            scan.terrain, scan.obstacle_mask, scan.is_valid, scan.od,
            (scan.num_y, scan.num_x), (x_final, y_final, final_yaw))
        global_maps.save_global_maps(self.global_grid, self.mission_folder, force=True)

        final_save_path = os.path.join(
            self.mission_folder, f"iteration_{self.visualization_counter}_FINAL_SCAN.png"
        ) if self.mission_folder else None

        visualize_grid_with_candidates(
            pts=scan.pts, terrain_real=scan.terrain, obstacle_mask=scan.obstacle_mask,
            robot_x=x_final, robot_y=y_final,
            candidates={'rejected': [], 'valid': []},
            chosen_point=None, iteration=self.visualization_counter, env=self.env,
            save_path=final_save_path, prm_graph=self.prm, chosen_path=None,
            cells_obstacle_dist=scan.od, valid_values=scan.valid,
            grad_values=scan.grad, rough_values=scan.rough
        )
        self.visualization_counter += 1
        ML.exploration_final_scan_done_last_scan_global()
