"""The attempt start, the part of GoalAttempt (see goal_attempt.py) that looks at the world:
the edge update on the scan, the robot node, the goal node and the first path (run in the
planning thread by attempt_cruise._start_in_thread)."""
import os
import time

import numpy as np

from spot_explorer import missionLog as ML
from spot_explorer.graphnav import map_recording
from spot_explorer.mission import mission_prm
from spot_explorer.perception import geometry, global_maps, spot_grid
from spot_explorer.records import HANDOFF, timing_add, visualize_grid_with_candidates


class ScanSteps:
    """Mixin of GoalAttempt: the state is GoalAttempt's, see its docstring for the map of the phases."""

    def _ensure_global_maps(self, cell_size=0.03):
        """GLOBAL MAPS: created at the first attempt (resolution of the local grid, 3 cm), then
        accumulated for the whole mission."""
        self.global_map, self.global_terrain_map = global_maps.ensure_global_maps(self.global_grid, cell_size)
        self.prm_graph.set_global_terrain_map(self.global_terrain_map)

    def _local_data_into_graph(self, scan):
        """Edge update on the scan of the cycle. Its terrain, slope and roughness are already in
        the PRM (planning_cycle.scan_into_maps, earlier in the same cycle); here the scan goes
        into the preliminary edge discard and the edges are rebuilt where there is new data."""
        shape = (scan.num_y, scan.num_x)
        # The scan just made also goes into the preliminary edge discard
        # (edge_evaluation.LIVE_PREFILTER_OD_M): at build time the global map has not yet
        # confirmed anything about this place, and the edges crossing the obstacles just
        # seen would stay valid. Here obstacle_distance is the raw one.
        self.prm_graph.set_live_obstacles(
            np.asarray(scan.od, dtype=np.float64).reshape(shape),
            np.asarray(scan.valid, dtype=np.float64).reshape(shape) >= spot_grid.TERRAIN_VALID_MIN,
            scan.grid_origin_x, scan.grid_origin_y, scan.cell_size, self.robot_x, self.robot_y, self.robot_yaw)

        t_build = time.perf_counter()
        # The candidate pairs are those of the mission graph (see mission_prm.build_mission_prm);
        # vetoes and weights are computed by PRM._evaluate_and_add_edge.
        mission_prm.rebuild_prm_edges(self.prm_graph, self.global_map)
        HANDOFF.mark("graph update")
        timing_add('graph construction', time.perf_counter() - t_build)
        ML.attempt_scan_timing_local_update_full_build(t_build, self.prm_graph.mission_graph.last_update)
        if self.prm_graph.live_veto_last:
            ML.attempt_scan_edges_edges_discarded_once_live(self)
        # A new attempt: the edges taken out for the previous attempt (_ATTEMPT_MARK) no longer
        # apply. The penalties are a layer separate from the edges, so they survive the
        # rebuilds WITHIN the attempt.
        self.prm_graph.clear_penalties_for_attempt()

    def _goal_and_path(self, scan):
        """Robot node, goal node (the attempt's goal point, target_x/target_y), starting
        breadcrumb and first path (path_waypoints, [] if there is none)."""
        # add_stop_node attaches the position to the suitable node instead of creating one.
        self.robot_node_id = self.prm_graph.add_stop_node(
            self.robot_x, self.robot_y, self.global_map, geometry.PRM_EDGE_SAFETY_MARGIN_M,
            label="attempt start")
        self.prm_graph.set_robot_node(self.robot_node_id, 0.0)
        HANDOFF.mark("robot node")

        # GraphNav breadcrumb at the attempt's starting point: it is the one the robot needs to
        # be able to go back to if the goal turns out to be a dead end. Robot still walking
        # after a hand-off: the waypoint of the goal just done is 10 cm
        # behind and the cruise left its breadcrumbs, so only with the usual spacing (each
        # waypoint costs ~0.4 s).
        moving = self.env.state.moving_pc is not None
        map_recording.graphnav_drop_breadcrumb(self.env, self.recordingInterface, self.robot_state_client, self.robot_node_id,
                                               force=not moving)
        HANDOFF.mark("breadcrumb")
        self.goal_id = self.prm_graph.add_stop_node(
            self.target_x, self.target_y, self.global_map, geometry.PRM_EDGE_SAFETY_MARGIN_M,
            label="goal of the attempt", is_robot=False)
        path_ids = self.prm_graph.find_path_dijkstra(self.robot_node_id, self.goal_id)
        HANDOFF.mark("goal node and path")

        if path_ids is None:
            ML.attempt_scan_no_path_to_goal(self)
            ML.attempt_scan_graph_disconnected_robot_start_coordinates(self)
            ML.attempt_scan_graph_disconnected_goal_coordinates(self)
        self.path_waypoints = [] if path_ids is None else self._waypoints_from_ids(path_ids)

        save_path = (os.path.join(self.mission_folder, f"iteration_{self.iteration}_start.png")
                     if self.mission_folder else None)
        visualize_grid_with_candidates(
            pts=scan.pts, terrain_real=scan.terrain, obstacle_mask=scan.obstacle_mask,
            robot_x=self.robot_x, robot_y=self.robot_y,
            candidates={'rejected': [], 'valid': [(float(self.target_x), float(self.target_y))]},
            chosen_point=(self.target_x, self.target_y), iteration=self.iteration, env=self.env,
            save_path=save_path, prm_graph=self.prm_graph,
            chosen_path=None if path_ids is None else [self.prm_graph.nodes[n] for n in path_ids],
            cells_obstacle_dist=scan.od, valid_values=scan.valid,
            grad_values=scan.grad, rough_values=scan.rough)
        HANDOFF.mark("figure data")

