"""
The planning cycle: scan -> global maps -> edges of the graph -> path -> frontier.

CruisePlanner runs the whole cycle in the frontier thread
(safe_frontier.ArcVerificationTracker.start_planning) at PLAN_PERIOD_S while the robot walks
(attempt_cruise.py), and publishes a plan that the main thread only reads.

While the thread plans, it is the only one touching graph and maps: the main thread sends
the motion commands and reads the plans, and takes graph and maps back only after
stop_planning() (which waits for the cycle running to end).
"""
import collections
import itertools
import os
import threading
import time

import numpy as np
from bosdyn.client.frame_helpers import BODY_FRAME_NAME, VISION_FRAME_NAME, get_a_tform_b, get_se2_a_tform_b

from spot_explorer import config as P
from spot_explorer.mission import cells
from spot_explorer.perception import geometry
from spot_explorer.perception import global_maps
from spot_explorer.perception import spot_grid
from spot_explorer.planning import edge_evaluation
from spot_explorer.planning import roadmap
from spot_explorer.planning import safe_frontier
from spot_explorer.records import MISSION_STATS, mission_z0
from spot_explorer.robot import motion
from spot_explorer.robot import connection
from spot_explorer.robot.errors import ROBOT_ERRORS, optional

PLAN_PERIOD_S = 0.4            # one cycle every 0.4 s at most (2.5 Hz)


def plan_period():
    """The period passed to the planning thread."""
    return PLAN_PERIOD_S
# Phases of a cycle, timed for the log: scan download, processing + global maps, edge
# refresh, Dijkstra, frontier + rotation checks, the rest (bundle, gait terrain).
PHASES = ('scan', 'maps', 'edges', 'path', 'frontier', 'other')
# The gait follows the terrain of the first metre of the confirmed stretch, the part walked
# before the next plan, not of all of it (up to 3 m).
GAIT_LOOKAHEAD_M = 1.0
# Ids of the switches (CruisePlanner.switch_info), unique for the whole mission: the cruise
# applies a switch once by its id, so an id must never come back, whichever planner made it.
_SWITCH_IDS = itertools.count(1)
PLAN_REPLAN_MARGIN = 0.10      # the new path must cost 10% less
CRUISE_BUNDLE_STEP_M = 0.5     # a scan bundle every this many metres walked in cruise
CRUISE_BUNDLE_REASON_S = 2.0   # and one when the frontier reason changes, at most this often
BUNDLE_QUEUE_MAX = 8           # bundles waiting for the saver thread; beyond, the oldest is dropped
# A rotation refused at a node (or at the start, with the robot within NODE_PASSED_M of the node
# ahead) closes the exits of that node the robot cannot turn to, for Dijkstra, and the path is
# searched again in the same cycle (CruisePlanner._close_turns). They open again once the robot
# is TURN_BLOCK_MARGIN_M farther from the node than it was (and at least roadmap.TURN_BLOCK_KEEP_M).
TURN_BLOCK_MARGIN_M = 0.30
# A node of the path within this of the robot is reached: one rule for the planner (robot_edge)
# and for the command sent (motion.PathCommand.send), motion.path_progress.
NODE_PASSED_M = motion.PATH_NODE_PASSED_M


class BundleSaver:
    """
    The scan bundles of the cruise are written by this thread, not by the planning thread:
    the planner hands over the arrays it already has (put) and goes on without waiting; here
    the extra layers are asked to Spot (SAVE_EXTRA_LAYERS: one request, mostly network waiting)
    and the file is written. If the saver falls behind, the oldest bundle waiting is dropped,
    never the planner held (MISSION_STATS['bundle_drops']). drain() at the end of the mission
    (summary), before the final summary.
    """

    def __init__(self):
        self._q = collections.deque()
        self._cv = threading.Condition()
        self._busy = False
        self._thread = None

    def put(self, path, local_grid, arrays):
        with self._cv:
            if len(self._q) >= BUNDLE_QUEUE_MAX:
                self._q.popleft()
                MISSION_STATS['bundle_drops'] = MISSION_STATS.get('bundle_drops', 0) + 1
            self._q.append((path, local_grid, arrays))
            if self._thread is None or not self._thread.is_alive():
                self._thread = threading.Thread(target=self._run, name="bundle_saver", daemon=True)
                self._thread.start()
            self._cv.notify_all()

    def _run(self):
        while True:
            with self._cv:
                while not self._q:
                    self._cv.wait()
                path, local_grid, arrays = self._q.popleft()
                self._busy = True
            try:
                with optional(f"[DATA SAVE] {os.path.basename(path)}"):
                    extra = {}
                    if local_grid is not None and P.SAVE_EXTRA_LAYERS:
                        for name, lay in local_grid.extra_layers(P.SAVE_EXTRA_LAYERS).items():
                            extra.update({name: lay['values'], f'{name}_origin': lay['origin'],
                                          f'{name}_cell': lay['cell']})
                        if extra:
                            # Asked here, after the scan of the bundle ('time'): when, to compare.
                            extra['extra_time'] = time.time()
                    os.makedirs(os.path.dirname(path), exist_ok=True)
                    np.savez_compressed(path, **arrays, **extra)
            finally:
                with self._cv:
                    self._busy = False
                    self._cv.notify_all()

    def drain(self, timeout=30.0):
        """Wait until every bundle handed over is written (at most timeout s). True if so."""
        t_end = time.time() + timeout
        with self._cv:
            while self._q or self._busy:
                left = t_end - time.time()
                if left <= 0:
                    return False
                self._cv.wait(left)
        return True


BUNDLE_SAVER = BundleSaver()


# =========================================================================================
# Steps shared with the navigation loop
# =========================================================================================
def scan_into_maps(local_grid, prm, global_map, global_terrain_map, scan, robot_xyyaw,
                   ground_label="scan-step"):
    """
    Process the scan, fold it into the global maps, local data into the PRM, snapshot for
    the frontier and free-space map. Fills scan (grid_origin_x/y, shape, grad_2d, ...).
    Returns (snapshot, time after the processing, time after the global maps).

    The snapshot must be created only once per scan: make_grid_snapshot also updates the
    temporal obstacle filter.
    """
    robot_x, robot_y, robot_yaw = robot_xyyaw
    scan.grid_origin_x, scan.grid_origin_y = local_grid.grid_origin(scan)
    scan.shape = (scan.num_y, scan.num_x)

    local_grid.process_scan(scan, robot_x, robot_y, robot_yaw, ground_label=ground_label)

    t_proc = time.perf_counter()
    body_core = global_maps.fold_scan_into_global_maps(
        global_map, global_terrain_map, scan.pts, scan.terrain, scan.obstacle_mask,
        scan.is_valid, scan.od, scan.shape, (robot_x, robot_y, robot_yaw))
    t_maps = time.perf_counter()

    scan.grad_2d = scan.grad.reshape(scan.shape)
    scan.rough_2d = scan.rough.reshape(scan.shape)
    scan.terrain_2d = scan.terrain.reshape(scan.shape)

    # The local data is always injected: it costs nothing (it stores the array references) and
    # it is needed anyway by sample_terrain_between_points for the gait of the leg about to
    # be travelled.
    prm.update_local_grid_data(
        grad_values_2d=scan.grad_2d,
        rough_values_2d=scan.rough_2d,
        terrain_values_2d=scan.terrain_2d,
        valid_2d=spot_grid.slope_usable_mask(scan.is_valid, scan.od, scan.shape),
        grid_origin_x=scan.grid_origin_x,
        grid_origin_y=scan.grid_origin_y,
        cell_size=scan.cell_size
    )

    # Snapshot of the scan just made: it is needed already here -- by the preliminary edge
    # discard in the refresh (see edge_evaluation.LIVE_PREFILTER_OD_M), by that of the nodes
    # in obstacles -- and then by the safe frontier.
    snap = safe_frontier.make_grid_snapshot(
        scan.od, scan.rough, scan.is_valid, scan.valid, scan.terrain,
        scan.num_x, scan.num_y, scan.grid_origin_x, scan.grid_origin_y, scan.cell_size,
        robot_x, robot_y, unwritten=scan.unwritten, robot_yaw=robot_yaw)

    # Free-space map: HERE, not together with global_map.update, because it needs the
    # filtered obstacle_distance that lives in the snapshot (see global_maps.update_clearance_map).
    # It is fed only by the planning cycle, so all observations go through the same filter.
    global_maps.update_clearance_map(global_map, scan.pts, snap, scan.is_valid, scan.unwritten,
                                     body_core, (robot_x, robot_y))
    return snap, t_proc, t_maps


def refresh_graph(prm, snap, global_map, robot_xyyaw, refresh, quiet=False):
    """
    Edges on the new data: live discard from the filtered snapshot, then (if refresh) the
    edge weights and slopes around the robot node, then the nodes inside obstacles out.
    Returns the nodes touched by the refresh (empty without refresh).

    quiet (cruise, a cycle every 0.4 s): no log lines and no mission statistics; the counts
    are left in prm.cycle_counts = (slopes recomputed, profile kept, untouched, edges out
    because of the live scan, nodes pruned) for the [CRUISE] line.
    """
    stats = {} if quiet else MISSION_STATS
    robot_x, robot_y, robot_yaw = robot_xyyaw
    # The preliminary edge discard reads the filtered obstacle_distance
    # (median over 3 scans + hysteresis), the same as the frontier.
    prm.set_live_snapshot(snap)
    if refresh:
        prm.needs_refresh = False
        touched_nodes = prm.refresh_local_edge_weights(
            global_map=global_map, edge_safety_margin=geometry.PRM_EDGE_SAFETY_MARGIN_M)
        stats['prm_refresh'] = stats.get('prm_refresh', 0) + 1
        n_new, n_reused, n_untouched = getattr(prm, 'refresh_counts_last', (0, 0, 0))
        if not quiet:
            for k, v in (('refresh_slopes_new', n_new), ('refresh_slopes_reused', n_reused),
                         ('refresh_edges_untouched', n_untouched)):
                MISSION_STATS[k] = MISSION_STATS.get(k, 0) + v
            settled = getattr(prm, 'settled_last', 0)
            if settled:
                MISSION_STATS['refresh_edges_settled'] = MISSION_STATS.get('refresh_edges_settled', 0) + settled
            print(f"[REFRESH] Incremental: slopes recomputed on {n_new} edges (new or better "
                  f"seen), profile kept on {n_reused}, {n_untouched} edges untouched"
                  + (f", {settled} settled (not checked)." if settled else "."))
        n_live = getattr(prm, 'live_veto_last', 0) + getattr(prm, 'live_prune_last', 0)
        stats['live_arc_vetoes'] = stats.get('live_arc_vetoes', 0) + n_live
        prm.cycle_counts = (n_new, n_reused, n_untouched, n_live, 0)
        if n_live and not quiet:
            print(f"[EDGES] {n_live} edges out of the graph because of the live scan "
                  f"({prm.live_veto_last} re-evaluated, {prm.live_prune_last} "
                  f"beyond the refresh radius), before the slope.")
    else:
        # No new data under the edges: the weights of the previous turn are kept and
        # there is no replan.
        touched_nodes = set()
        stats['prm_refresh_skipped'] = stats.get('prm_refresh_skipped', 0) + 1

    # Nodes inside obstacles: out of the graph (see prune_prm_nodes_in_obstacles).
    pruned_nodes = roadmap.prune_prm_nodes_in_obstacles(prm, snap)
    roadmap.update_obstacle_costs(prm, snap, global_map)
    if quiet:
        prm.cycle_counts = getattr(prm, 'cycle_counts', (0, 0, 0, 0, 0))[:4] + (len(pruned_nodes),)
    elif pruned_nodes:
        MISSION_STATS['nodes_pruned'] += len(pruned_nodes)
        print(f"[NODES] {len(pruned_nodes)} nodes discarded: less than "
              f"{P.PRM_NODE_MIN_CLEARANCE_M:.2f} m of free space where we see them "
              f"(first: {pruned_nodes[:8]}).")
    return touched_nodes


def graph_window_arrays(prm, scan, margin_m=1.0):  # ADD 26-11: graph of the moment in the scan bundles
    """The PRM graph as it is at this scan, around its window (window + margin_m): nodes and
    edges still in the graph, i.e. after the vetoes of the live scan (they remove the edges
    from prm.edges). Saved in the scan bundles (prm_live_*): the *_vis.npz views are saved
    only at the attempt start, so the viewers drew over every scan the graph of the start,
    with the edges discarded since. Called in the planning thread, which owns the graph (the
    saver thread only writes the arrays). Empty arrays if not available."""
    try:
        n_y, n_x = scan.shape
        x0, y0 = scan.grid_origin_x - margin_m, scan.grid_origin_y - margin_m
        x1 = scan.grid_origin_x + n_x * scan.cell_size + margin_m
        y1 = scan.grid_origin_y + n_y * scan.cell_size + margin_m
        inside = {int(i): (float(p[0]), float(p[1])) for i, p in list(prm.nodes.items())
                  if x0 <= p[0] <= x1 and y0 <= p[1] <= y1}
        edges = [(a, int(b)) for a in inside for b, _w in list(prm.edges.get(a, ()))
                 if a < int(b) and int(b) in inside]
        ids = np.array(sorted(inside), dtype=np.int64)
        return dict(prm_live_node_ids=ids,
                    prm_live_node_xy=np.array([inside[i] for i in ids.tolist()], dtype=np.float64).reshape(-1, 2),
                    prm_live_edges=np.array(edges, dtype=np.int64).reshape(-1, 2))
    except Exception:
        return dict(prm_live_node_ids=np.empty(0, np.int64), prm_live_node_xy=np.empty((0, 2)),
                    prm_live_edges=np.empty((0, 2), np.int64))


def scan_bundle_arrays(scan, snap, local_grid, robot_xyz, robot_yaw):
    """The layers of a processed scan for its bundle (scans/*.npz, see SAVE_SCAN_BUNDLES):
    grid, filtered snapshot, masks, geometry and robot pose. The caller adds the path, the
    frontier and the decision."""
    shape = scan.shape
    gf = local_grid.last_ground_filter
    return dict(
        terrain_raw=np.asarray(scan.terrain_raw, dtype=np.float32).reshape(shape),
        terrain_valid_raw=np.asarray(scan.valid, dtype=np.float32).reshape(shape),
        obstacle_distance=np.asarray(scan.od, dtype=np.float32).reshape(shape),
        # Spot's own, before low_obstacles (equal to obstacle_distance with the filter off).
        obstacle_distance_spot=np.asarray(getattr(scan, 'od_spot', scan.od), dtype=np.float32).reshape(shape),
        # The layer the frontier DECIDES on (median over the last readings + hysteresis,
        # see safe_frontier._ObstacleHistory) and the latch mask. Without these
        # two an offline replay cannot reproduce the blocks that come from the
        # thread's readings during the move. Same orientation as the others:
        # (num_y, num_x), row = y.
        obstacle_distance_filtered=np.asarray(snap.obstacle_dist, dtype=np.float32),
        blocked_latch=(np.zeros(shape, bool) if snap.blocked_latch is None
                       else np.asarray(snap.blocked_latch, dtype=bool)),
        terrain_corrected=np.asarray(scan.terrain, dtype=np.float32).reshape(shape),
        is_valid=np.asarray(scan.is_valid, dtype=bool).reshape(shape),
        roughness=np.asarray(scan.rough, dtype=np.float32).reshape(shape),
        gradient=np.asarray(scan.grad, dtype=np.float32).reshape(shape),
        obstacle_mask=np.asarray(scan.obstacle_mask, dtype=np.int8).reshape(shape),
        footprint_mask=(np.zeros(shape, bool) if scan.footprint_mask is None
                        else np.asarray(scan.footprint_mask, dtype=bool).reshape(shape)),
        grid_origin=np.array([scan.grid_origin_x, scan.grid_origin_y]), cell_size=scan.cell_size,
        robot_xyz=np.array(robot_xyz), robot_yaw=robot_yaw,
        ground_z=np.nan if gf.get('ground_z') is None else gf['ground_z'],
        ground_n_above=gf.get('n_above', 0),
        mission_z0=mission_z0(),
        terrain_raw_zero=np.nan if spot_grid.raw_zero(scan.grids_data) is None else spot_grid.raw_zero(scan.grids_data),
        terrain_scale=np.nan if not spot_grid.raw_scale(scan.grids_data) else spot_grid.raw_scale(scan.grids_data),
        unwritten=np.asarray(scan.unwritten, dtype=bool).reshape(shape))


def _edge_in_graph(prm, a, b):
    return any(n == b for n, _w in prm.edges.get(a, []))


# =========================================================================================
# CRUISE: the whole cycle, in the frontier thread
# =========================================================================================
class CruisePlanner:
    """
    One call = one planning cycle while the robot walks along path_ids towards goal_id:

      1. fresh scan, robot pose from the same snapshot of transforms as the grid;
      2. global maps, local data into the PRM, snapshot, free-space map (scan_into_maps);
      3. where the robot is along the path (prev -> next), the next node becomes the robot
         node (centre of the refresh);
      4. edges refreshed at every cycle (the window moves with the robot), nodes in
         obstacles out (refresh_graph);
      5. Dijkstra from the next node to the goal, with the stability margin of the
         the path changes only if the new one costs 10% less (PLAN_REPLAN_MARGIN). If the edge being
         walked is closed (out of the graph, or closed by the frontier), from the robot
         instead: a temporary node linked to the nodes around it with the checks and the
         cost of every edge (edge_evaluation.connect_point);
      6. safe frontier on [robot] + path and the stretch confirmed free (allowed_advance).
         An edge on which the frontier closes the path (obstacle, roughness, slope; not within
         GOAL_REACHED_TOLERANCE_M of the goal) goes out (a link of the robot for the cycle,
         a graph edge for the attempt) and 5-6 run again (closed_edge): graph and frontier
         say the same.

    Returns the plan (dict):
      status      'ok'; 'no_path' (no path from the robot: the previous one is kept);
                  'no_scan'; 'error'
      robot       (x, y, yaw) of the scan
      ids         path node ids from the next node to the goal
      polyline    [(x, y) robot] + positions of ids
      frontier    compute_safe_frontier on polyline (decision threshold, without the exit
                  rule from a tight space: see allow_escape)
      advance     metres of polyline confirmed free for the robot centre (allowed_advance),
                  shortened to the first corner where the rotation on the spot is not clear
      confirmed   polyline cut at advance: the points to give to motion.PathCommand
      turn_stop   node where the confirmed stretch stops because the rotation there is not
                  clear, forward or backward ('start' at the robot; None otherwise)
      backward    one bool per edge of confirmed: walked backwards (see _turns_within)
      turns       one signed rotation per point of confirmed, checked on the spot there (0 =
                  none): its sign is the side the command turns on (_turns_within, _turn)
      terrain     (slope, roughness): the worst over the edges of the confirmed stretch, for
                  the gait (motion.select_mobility_params)
      to_goal     True if the confirmed stretch reaches the goal
      edges       prm.cycle_counts of the refresh (see refresh_graph)
      replanned   True if this cycle changed the path
      cycle_s     duration of the cycle
    """

    def __init__(self, local_grid, global_grid, prm, robot_state_client, goal_id, path_ids):
        self.local_grid = local_grid
        self.global_map = global_grid.global_occupancy_map
        self.global_terrain_map = global_grid.global_terrain_map
        self.prm = prm
        self.robot_state_client = robot_state_client
        self.set_path(path_ids, goal_id)
        self.cycles = 0
        self.replans = 0
        self.last_scan = None
        self.last_snap = None
        # Scan bundles for the review (mission_viewer): dict(folder, iteration, cell,
        # loop_iter) set by the cruise, None = none. One every CRUISE_BUNDLE_STEP_M.
        self.bundle = None
        self._bundle_xy = None
        self._bundle_why = None          # (frontier reason, time) of the last bundle saved
        self.bundle_seq = 0              # added to the cycle number in the bundle names
        # (env, row, col) of the target cell: every plan says how much the global map has seen
        # of what the goal is for ('cell_seen', see cells.goal_seen_fraction: the cell, or the
        # area the goal source gave the goal). None = not computed.
        self.seen_cell = None
        # The next cell is prepared here, in the planning thread (see attempt_cruise):
        # the main thread sets switch_job (a callable job(planner, scan, robot) -> dict), the
        # next cycle runs it once on its fresh scan, before planning, and the plan carries its
        # result as 'switch'. The job may change goal_id, path_ids and seen_cell.
        self.switch_job = None
        # Its result stays in every plan until the main thread has applied it (switch_info,
        # cleared by the main thread; 'id' to apply it once): the tracker publishes only the
        # last plan, so a plan carrying the switch could be overwritten before it is read.
        self.switch_info = None
        # No path to the goal (attempt_cruise._on_no_path): job(planner, scan, robot, prev, next)
        # -> dict; the thread itself chooses another goal or the next cell, the plan carries it
        # as 'switch' (as switch_job). None = the main thread handles the 'no_path'.
        self.no_path_job = None
        # The main thread found no way on at the end of the confirmed stretch (or Spot reports
        # the point blocked again): the reason, and the next cycle treats the goal as one without
        # a path (no_path_job). None = nothing asked. Set by the main thread, read and cleared here.
        self.block_request = None
        self.target_cell, self.tried_goals, self.repicks = None, [], 0
        # Times of the cycle, for the log: seconds per phase (PHASES) of every cycle, and the
        # interval between the acquisition times of two consecutive Spot grids (0 = the same
        # grid read again: the cycle was faster than Spot's update).
        self.phase_s = {k: [] for k in PHASES}
        self.grid_dt = []
        self._grid_t = None
        self.skipped = 0                   # cycles not processed (see _skip_grid)
        self._processed_t = None           # time.time() of the last cycle processed

    def _grid_time(self, scan):
        try:
            t = scan.proto.local_grid.acquisition_time
        except AttributeError:             # a grid without its acquisition time (the test fakes)
            return None
        t = t.seconds + t.nanos * 1e-9
        dt = None if self._grid_t is None else t - self._grid_t
        self._grid_t = t
        if dt is not None:
            self.grid_dt.append(dt)
        return dt

    def set_path(self, path_ids, goal_id):
        """The path to follow from now (path_ids, from the node the robot starts from or the
        edge it is walking) towards goal_id."""
        self.goal_id = goal_id
        self.path_ids = list(path_ids)
        self._seg = 0                      # edge of path_ids being walked

    def _path(self, scan, robot, prev_id, next_id, k, status, remainder, from_robot):
        """Dijkstra to the goal, stability margin PLAN_REPLAN_MARGIN: from the next node, or
        from_robot from the robot's temporary node (see __call__). No path: no_path_job, if
        set, chooses another goal. Returns (status, remainder, replanned, switched): switched
        = this call set switch_info."""
        tmp = edge_evaluation.TEMP_NODE
        blocked = self.block_request if self.no_path_job is not None and status == 'ok' else None
        if blocked is not None:
            # The goal blocked for the main thread: as a goal without a path, at once.
            self.block_request = None
            self.prm.remove_point()             # the jobs choose goals among the real nodes
            self.switch_info = dict(self.no_path_job(self, scan, robot, prev_id, next_id, why=blocked),
                                    id=next(_SWITCH_IDS))
            if self.switch_info.get('ids'):
                return status, list(self.switch_info['ids']), True, True
            return 'no_path', remainder, False, True
        if not from_robot and next_id == self.goal_id:
            return status, remainder, False, False
        if from_robot:
            found = self.prm.find_path_dijkstra(tmp, self.goal_id, current_path_ids=[tmp] + remainder,
                                                margin=PLAN_REPLAN_MARGIN)
            new_ids = None if found is None else found[1:]
        else:
            new_ids = self.prm.find_path_dijkstra(next_id, self.goal_id, current_path_ids=remainder,
                                                  margin=PLAN_REPLAN_MARGIN)
        if new_ids is None:
            self.prm.remove_point()             # the jobs choose goals among the real nodes
        if new_ids is None and self.no_path_job is not None and status == 'ok':
            self.switch_info = dict(self.no_path_job(self, scan, robot, prev_id, next_id), id=next(_SWITCH_IDS))
            if self.switch_info.get('ids'):
                return status, list(self.switch_info['ids']), True, True
            return 'no_path', remainder, False, True
        if new_ids is None:
            return ('no_path' if status == 'ok' else status), remainder, False, False
        if new_ids == remainder:
            return status, remainder, False, False
        if new_ids[0] == next_id:
            self.path_ids = self.path_ids[:k + 1] + list(new_ids)
        else:
            # Another way from where the robot is: the robot is between the end of its edge it
            # leaves behind and the new first node.
            behind = next_id if new_ids[0] == prev_id else prev_id
            self.path_ids = ([behind] if behind != new_ids[0] else []) + list(new_ids)
            self._seg = 0
        self.replans += 1
        MISSION_STATS['replan_count'] += 1
        nx, ny = self.prm.get_node_position(new_ids[0])
        if not from_robot:
            print(f"[CRUISE] Replan from node {next_id}: {len(new_ids)} nodes to the goal (cycle {self.cycles}).")
            return status, list(new_ids), True, False
        print(f"[CRUISE] Replan from the robot at ({robot[0]:.2f}, {robot[1]:.2f}) via node {new_ids[0]} "
              f"({nx:.2f}, {ny:.2f}): {len(new_ids)} nodes to the goal (cycle {self.cycles}).")
        return status, list(new_ids), True, False

    def pose_now(self, fallback):
        """(x, y, yaw) of the body in VISION now, from the robot state; fallback (the pose of
        the scan) if it cannot be read."""
        try:
            tf = get_se2_a_tform_b(self.robot_state_client.get_robot_state().kinematic_state.transforms_snapshot,
                                   VISION_FRAME_NAME, BODY_FRAME_NAME)
            return float(tf.x), float(tf.y), float(tf.angle)
        except ROBOT_ERRORS:
            return fallback

    def robot_edge(self, robot):
        """(seg, prev, next): the edge of the path the robot (x, y, ...) is walking, by the rule of
        the command sent too (motion.path_progress: in order, an edge is left once its end node is
        reached)."""
        coords = [self.prm.get_node_position(n) for n in self.path_ids]
        _, seg = motion.path_progress(coords, robot[0], robot[1], from_seg=self._seg)
        k = min(seg, len(self.path_ids) - 2) if len(self.path_ids) > 1 else 0
        nxt = self.path_ids[k + 1] if len(self.path_ids) > 1 else self.path_ids[0]
        return seg, self.path_ids[k], nxt

    def _skip_grid(self, grid_dt, now):
        """True to publish nothing for this cycle (grid_dt: seconds since the previous Spot
        grid, 0 = the same grid). Every grid is processed."""
        return False

    def __call__(self):
        t0 = time.perf_counter()
        ph = {}
        scan = self.local_grid.fetch_scan(self.robot_state_client, timeout=spot_grid.SCAN_TIMEOUT_S, max_attempts=1)
        if scan is None:
            return dict(status='no_scan', error=getattr(self.local_grid, 'last_fetch_problem', None) or '',
                        cycle_s=time.perf_counter() - t0)
        t = time.perf_counter(); ph['scan'] = t - t0
        grid_dt = self._grid_time(scan)
        now = time.time()
        if self._skip_grid(grid_dt, now):
            self.skipped += 1
            return None
        self._processed_t = now
        robot = _pose_of_scan(scan)
        snap, _, _ = scan_into_maps(self.local_grid, self.prm, self.global_map, self.global_terrain_map,
                                    scan, robot, ground_label=None)
        self.last_scan, self.last_snap = scan, snap
        t1 = time.perf_counter(); ph['maps'] = t1 - t; t = t1
        self.cycles += 1
        if self.switch_job is not None:
            job, self.switch_job = self.switch_job, None
            self.switch_info = dict(job(self, scan, robot), id=next(_SWITCH_IDS))
            t1 = time.perf_counter(); ph['switch'] = t1 - t; t = t1
        switch = self.switch_info

        # Where the robot is along the path (the nodes passed, the next one) on the scan.
        self._seg, prev_id, next_id = self.robot_edge(robot)
        self.prm.set_robot_node(next_id, 0.0)

        refresh_graph(self.prm, snap, self.global_map, robot, refresh=True, quiet=True)
        t1 = time.perf_counter(); ph['edges'] = t1 - t; t = t1

        # The heavy part (maps, edges) is done on the scan; the plan starts where the robot is
        # now (it walked on meanwhile, still inside the scan), and it is published at once.
        # The checks of the plan (links of the robot, frontier) see the body where it is now.
        robot = self.pose_now(robot)
        snap = snap.at(*robot)
        self.prm.set_live_snapshot(snap)
        self.prm.prune_turn_blocks(robot[0], robot[1])
        self._seg, prev_id, next_id = self.robot_edge(robot)
        k = min(self._seg, len(self.path_ids) - 2) if len(self.path_ids) > 1 else 0

        status, replanned = 'ok', False
        remainder = self.path_ids[k + 1:]
        # Dijkstra from the next node, the path of the graph. If the edge being walked is closed
        # -- out of the graph, or closed by the frontier -- from where the robot is: a temporary
        # node linked to the nodes around it with the checks and the cost of every edge
        # (connect_point), so the way on can be the next node, the one it came from or another.
        # One rule graph/frontier: an edge on which the frontier closes the path (obstacle,
        # roughness, slope) is closed in the graph too, and Dijkstra looks again in the same
        # cycle. Each round takes one edge out (finite): it ends with an open path or no path.
        tmp = edge_evaluation.TEMP_NODE
        from_robot = prev_id != next_id and not _edge_in_graph(self.prm, prev_id, next_id)
        dropped = []
        try:
            while True:
                if from_robot and tmp not in self.prm.nodes:
                    self.prm.connect_point(robot[0], robot[1], self.global_map, geometry.PRM_EDGE_SAFETY_MARGIN_M)
                switched = self._path(scan, robot, prev_id, next_id, k, status, remainder, from_robot)
                status, remainder, replanned = switched[0], switched[1], replanned or switched[2]
                switch = self.switch_info
                polyline = [(robot[0], robot[1])] + [self.prm.get_node_position(n) for n in remainder]
                frontier = safe_frontier.compute_safe_frontier(polyline, snap, allow_escape=False)
                first = tmp if from_robot else prev_id
                edge = closed_edge(polyline, [first] + remainder, frontier)
                if edge is None or status != 'ok' or switched[3] or edge in dropped:
                    break
                if not from_robot and edge[0] == first:
                    # The edge being walked is closed: the way on from where the robot is.
                    from_robot = True
                    MISSION_STATS['cruise_from_robot'] = MISSION_STATS.get('cruise_from_robot', 0) + 1
                    print(f"[CRUISE] Edge being walked {edge[0]}->{edge[1]} closed by {frontier['reason']}: "
                          f"path from the robot (cycle {self.cycles}).")
                    continue
                dropped.append(edge)
                if tmp in edge:
                    # The link from the robot: out for this cycle (the next one links it again).
                    self.prm._set_edge(*edge, None)
                else:
                    # Out for the attempt: the refresh may put the edge back, its penalty keeps
                    # it out of the paths (as cell_attempt._drop_edge 'attempt').
                    roadmap.mark_edge_blocked_soft(self.prm, *edge)
                    self.prm.edge_penalty_persistent[(min(edge), max(edge))] = self.prm._ATTEMPT_MARK
                MISSION_STATS['cruise_edge_drops'] = MISSION_STATS.get('cruise_edge_drops', 0) + 1
                print(f"[CRUISE] Path closed by {frontier['reason']} on edge "
                      f"{'robot' if edge[0] == tmp else edge[0]}->{edge[1]}: "
                      f"another way (cycle {self.cycles}).")
        finally:
            self.prm.remove_point()

        t1 = time.perf_counter(); ph['path'] = t1 - t; t = t1
        advance = walk_advance(polyline, frontier)
        commit = getattr(self, '_commit', None)
        if from_robot or not remainder or commit is None or commit[0] != remainder[0]:
            commit = None
        advance, turn_stop, backward, turns = self._turns_within(polyline, remainder, advance, snap, robot[2],
                                                                 first=commit and commit[1:])
        if turn_stop is not None and status == 'ok' and not from_robot:
            turned = self._close_turns(robot, polyline, remainder, backward, turn_stop, snap, k, prev_id)
            if turned is not None:
                polyline, remainder, frontier, advance, turn_stop, backward, turns = turned
                replanned = True
        # The way the edge ahead is walked is decided once, when the robot starts it (_turns_within,
        # first): kept while the robot walks to the same node, decided again at the next node.
        if from_robot or not remainder or not backward:
            self._commit = None
        elif (commit is not None and commit[1] == backward[0]
              and (not turns[0] or not commit[2] or np.sign(turns[0]) == commit[2])):
            pass                                    # the decision of the edge holds
        else:                                       # decided now: the rotation checked, where
            rot = (polyline[0][0], polyline[0][1], float(robot[2]), turns[0]) if turns and turns[0] else None
            self._commit = (remainder[0], backward[0], float(np.sign(turns[0])) if rot else 0.0, rot)
        confirmed = _cut_polyline(polyline, advance)
        backward = backward[:max(len(confirmed) - 1, 0)]
        turns = turns[:len(confirmed)]
        t1 = time.perf_counter(); ph['frontier'] = t1 - t; t = t1
        path_len = float(sum(np.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(polyline, polyline[1:])))
        self._diag_heading(robot, confirmed, backward, remainder, prev_id, next_id, from_robot)  # ADD 26-11: diagnostic
        self._save_bundle(scan, snap, robot, polyline, remainder, next_id, frontier, advance, confirmed)
        terrain = self._terrain(confirmed, remainder)
        cell_seen = (cells.goal_seen_fraction(self.seen_cell[0], self.global_map, *self.seen_cell[1:],
                                              goal_xy=self.prm.get_node_position(self.goal_id))
                     if self.seen_cell is not None and self.global_map is not None else None)
        ph['other'] = time.perf_counter() - t
        for k, v in ph.items():
            self.phase_s.setdefault(k, []).append(v)
        return dict(status=status, robot=robot, ids=list(remainder), polyline=polyline,
                    frontier=frontier, advance=advance, confirmed=confirmed, replanned=replanned,
                    turn_stop=turn_stop, backward=backward, turns=turns, terrain=terrain,
                    to_goal=(turn_stop is None and advance >= path_len - 0.01),
                    edges=getattr(self.prm, 'cycle_counts', None), cell_seen=cell_seen, switch=switch,
                    phases=ph, grid_dt=grid_dt, cycle_s=time.perf_counter() - t0)

    def timing_summary(self):
        """'scan 0.09 maps 0.04 ... | Spot grid every 0.20 s, N read twice' on the medians, or ''."""
        if not self.phase_s['scan']:
            return ''
        txt = ' '.join(f"{k} {np.median(v):.2f}" for k, v in self.phase_s.items() if v)
        if self.grid_dt:
            dt = np.array(self.grid_dt)
            new = dt[dt > 1e-6]
            txt += (f" | Spot grid every {np.median(new):.2f} s" if new.size else " | Spot grid never new") \
                + f", {int(np.sum(dt <= 1e-6))} read twice out of {dt.size}" \
                + (f" ({self.skipped} not processed)" if self.skipped else "")
        g = getattr(self.local_grid, 'ground_from_grid', None)
        if g:
            txt += f" | ground height from the grid {g['grid']}, from a robot state request {g['robot_state']}"
        return txt

    # ADD 26-11: diagnostic of the robot spinning on the spot with the frontier goals (26-11 17:14,
    # slope: ~160 s turning between -30 and -168 deg near (1.0, 0.05) while every plan said
    # "1.8 m confirmed ahead, 3 nodes", with the goal 0.85 m ahead). A [CRUISE-DIAG] line, and a
    # scan bundle, when the heading the path asks at its start differs from the robot's by more
    # than DIAG_HEADING_DEG, or flips by more than 90 deg from the previous plan. Log only.
    DIAG_HEADING_DEG = 45.0
    DIAG_EVERY_S = 1.0           # at most one line per second, a flip always

    def _diag_heading(self, robot, confirmed, backward, ids, prev_id, next_id, from_robot):  # ADD 26-11
        try:
            seg = next(((a, b) for a, b in zip(confirmed, confirmed[1:])
                        if np.hypot(b[0] - a[0], b[1] - a[1]) > 0.05), None)
            if seg is None:
                return
            (ax, ay), (bx, by) = seg
            d = float(np.arctan2(by - ay, bx - ax)) + (np.pi if backward and backward[0] else 0.0)
            wrap = lambda a: float(np.arctan2(np.sin(a), np.cos(a)))
            gap = np.degrees(wrap(d - robot[2]))
            last = getattr(self, '_diag_last', None)
            flip = last is not None and abs(wrap(d - last)) > np.pi / 2
            now = time.time()
            if (abs(gap) > self.DIAG_HEADING_DEG and now - getattr(self, '_diag_t', 0.0) >= self.DIAG_EVERY_S) or flip:
                print(f"[CRUISE-DIAG] cycle {self.cycles}: path asks heading {np.degrees(wrap(d)):.0f} deg, robot "
                      f"{np.degrees(robot[2]):.0f} deg (gap {gap:+.0f})"
                      + (f", FLIPPED from {np.degrees(last):.0f} deg of the previous plan" if flip else "")
                      + f" | robot ({robot[0]:.2f}, {robot[1]:.2f}) on edge {prev_id}->{next_id}, path "
                      f"{'from the robot' if from_robot else 'from the edge'}, nodes {list(ids)[:5]}, first points "
                      f"{[(round(float(p[0]), 2), round(float(p[1]), 2)) for p in confirmed[:3]]}, backward {list(backward)[:3]}")
                self._diag_t = now
                self._diag_force_bundle = True     # the next _save_bundle writes this scan
            self._diag_last = d
        except Exception:
            pass

    def _save_bundle(self, scan, snap, robot, polyline, ids, next_id, frontier, advance, confirmed):
        """A scan bundle (decision 'cruise', target = end of the
        confirmed stretch), every CRUISE_BUNDLE_STEP_M walked, and when the reason of the
        frontier changes (at most one every CRUISE_BUNDLE_REASON_S): turning on the spot or held
        by the frontier the robot does not walk, and those scans would be missing. Never
        raises."""
        if self.bundle is None or not P.SAVE_SCAN_BUNDLES:
            return
        now = time.time()
        walked = (self._bundle_xy is None or np.hypot(robot[0] - self._bundle_xy[0],
                                                      robot[1] - self._bundle_xy[1]) >= CRUISE_BUNDLE_STEP_M)
        new_reason = (self._bundle_why is not None and frontier['reason'] != self._bundle_why[0]
                      and now - self._bundle_why[1] >= CRUISE_BUNDLE_REASON_S)
        diag = getattr(self, '_diag_force_bundle', False)   # ADD 26-11: a [CRUISE-DIAG] line asked for this scan
        self._diag_force_bundle = False
        if not (walked or new_reason or diag):
            return
        with optional("[CRUISE] scan bundle"):
            b = self.bundle
            tf = get_a_tform_b(scan.proto.local_grid.transforms_snapshot, VISION_FRAME_NAME, BODY_FRAME_NAME)
            goal = self.prm.get_node_position(self.goal_id)
            # Written by the saver thread, with the layers saved only (SAVE_EXTRA_LAYERS:
            # intensity, no_step) asked to Spot there: the planner does not wait for either.
            BUNDLE_SAVER.put(
                os.path.join(b['folder'], "scans",
                             f"scan_it{b['iteration']:03d}_cell{b['cell'][0]}_{b['cell'][1]}_"
                             f"{b['loop_iter']:03d}_cruise{self.bundle_seq + self.cycles:03d}.npz"),
                self.local_grid, dict(
                time=time.time(), iteration=b['iteration'], cell=np.array(b['cell']), loop_iter=b['loop_iter'],
                **scan_bundle_arrays(scan, snap, self.local_grid, (robot[0], robot[1], tf.position.z), robot[2]),
                **graph_window_arrays(self.prm, scan),  # ADD 26-11: graph of this scan, for the viewers
                **self._frontier_arrays(),
                polyline=np.array(polyline), path_node_ids=np.array(ids), robot_node_id=next_id,
                goal_xy=np.array(goal if goal is not None else (np.nan, np.nan)),
                frontier_dist=frontier['dist'], frontier_reason=frontier['reason'],
                frontier_stop_xy=np.array(frontier['stop_xy']),
                frontier_value=np.nan if frontier['value'] is None else frontier['value'],
                frontier_od_robot=frontier['od_robot'], frontier_half_along=frontier['half_along'],
                frontier_clearance=frontier['clearance_nominal'], frontier_path_len=frontier['path_len'],
                allowed_advance=advance, keep_heading=False, no_progress=0,
                decision_kind='cruise', decision_target=np.array(confirmed[-1], dtype=np.float64)))
            self._bundle_xy = (robot[0], robot[1])
            self._bundle_why = (frontier['reason'], now)
            MISSION_STATS['scan_bundles'] += 1

    def _frontier_arrays(self):
        """The global frontier nodes of now (frontier.frontier_nodes: seen free, inside the mission,
        with a valid edge towards a node never seen) for the viewers: prm_frontier_ids, _xy. Only
        when a bundle is saved, not at every cycle. Empty without the mission grid (seen_cell)."""
        from spot_explorer.mission import frontier          # here: frontier imports this module
        env = self.seen_cell[0] if self.seen_cell is not None else None
        ids = sorted(frontier.frontier_nodes(self.prm, self.global_map, env)) if env is not None else []
        xy = np.array([self.prm.nodes[i] for i in ids], dtype=np.float64).reshape(-1, 2)
        return dict(prm_frontier_ids=np.array(ids, dtype=np.int64), prm_frontier_xy=xy)

    def _close_turns(self, robot, polyline, remainder, backward, turn_stop, snap, k, prev_id):
        """
        The rotation at node X of the path is not clear (turn_stop; 'start': at the robot, used
        only within NODE_PASSED_M of the node behind or ahead, the nearer, which is then X): Dijkstra does not see
        rotations, and without this it would give the same path at every cycle. Every exit of X
        is checked with the same rule as _turns_within (forward or backward, from the heading
        the robot arrives with), the ones it cannot turn to are closed (PRM.block_turns) and the
        path is searched again now: another exit of X, or back along the edge it came from
        (walked backwards, with the turn at the node before), or another way. 'start': X is
        passed beside, the path goes on from the robot. Returns (polyline, ids, frontier,
        advance, turn_stop, backward, turns) of the new path, or None (nothing closed, or no path
        without the closed exits: the plan stays as it was).
        """
        prm = self.prm
        if not remainder:
            return None
        if turn_stop == 'start':
            near = [(float(np.hypot(prm.nodes[n][0] - robot[0], prm.nodes[n][1] - robot[1])), i, n)
                    for i, n in ((k, prev_id), (k + 1, remainder[0])) if n in prm.nodes]
            if not near:
                return None
            dist, first, node = min(near)
            if node == self.goal_id or dist > NODE_PASSED_M:
                return None
            px, py, h = robot[0], robot[1], float(robot[2])
            limit = geometry.ROTATION_CHECK_MIN_DYAW_DEG
        else:
            node = turn_stop
            if node not in remainder:
                return None
            j = remainder.index(node) + 1                     # the node in polyline
            (ax, ay), (px, py) = polyline[j - 1], polyline[j]
            if np.hypot(px - ax, py - ay) < 0.05:
                h = float(robot[2]) if j == 1 else None
            else:
                h = float(np.arctan2(py - ay, px - ax)) + (np.pi if j - 1 < len(backward) and backward[j - 1] else 0.0)
            if h is None:
                return None
            limit = motion.PATH_TURN_IN_PLACE_DEG
            first = k + 1
        limit = np.radians(limit)
        exits, closed = 0, []
        for v, w in prm.edges.get(node, []):
            if v == edge_evaluation.TEMP_NODE or not np.isfinite(prm.effective_weight(node, v, w)):
                continue
            exits += 1
            vx, vy = prm.get_node_position(v)
            d = float(np.arctan2(vy - py, vx - px))
            if self._turn(snap, px, py, h, d, limit) is None:
                closed.append(v)
        if not closed:
            return None
        prm.block_turns(node, closed, keep_m=np.hypot(px - robot[0], py - robot[1]) + TURN_BLOCK_MARGIN_M)
        MISSION_STATS['cruise_turn_blocks'] = MISSION_STATS.get('cruise_turn_blocks', 0) + 1
        where = f"node {node}" + (f" (the start, robot {np.hypot(px - prm.nodes[node][0], py - prm.nodes[node][1]):.2f} m "
                                  f"from it)" if turn_stop == 'start' else "")
        new_ids = prm.find_path_dijkstra(node if turn_stop == 'start' else remainder[0], self.goal_id)
        if new_ids is None or (turn_stop == 'start' and len(new_ids) < 2):
            print(f"[CRUISE] Rotation not clear at {where}: {len(closed)} exits out of {exits} closed, "
                  f"no other way from there (cycle {self.cycles}).")
            return None
        ids = list(new_ids[1:]) if turn_stop == 'start' else list(new_ids)
        polyline = [(robot[0], robot[1])] + [prm.get_node_position(n) for n in ids]
        frontier = safe_frontier.compute_safe_frontier(polyline, snap, allow_escape=False)
        advance, stop, back, turns = self._turns_within(polyline, ids, walk_advance(polyline, frontier), snap, robot[2])
        self.path_ids = self.path_ids[:first] + list(new_ids)
        self._seg = max(first - 1, 0) if first <= k else self._seg
        self.replans += 1
        MISSION_STATS['replan_count'] += 1
        via = ids[ids.index(node) + 1] if node in ids[:-1] else ids[0]
        print(f"[CRUISE] Rotation not clear at {where}: {len(closed)} exits out of {exits} closed, "
              f"new path through node {via}, {len(ids)} nodes to the goal, {advance:.2f} m confirmed"
              + (f", rotation not clear at node {stop}" if stop is not None else "") + f" (cycle {self.cycles}).")
        return polyline, ids, frontier, advance, stop, back, turns

    @staticmethod
    def _turn(snap, x, y, h, d, limit):
        """
        How the body, at (x, y) with heading h, gets along direction d: (dyaw, backward), or None
        if it cannot. dyaw is the signed rotation, its sign the side it turns on. One rule, the
        same for the confirmed stretch (_turns_within) and for the exits of a node (_close_turns):
        a rotation within `limit` is made while walking (no check); a bigger one is made on the
        spot and checked (geometry.rotation_is_clear, the area the body sweeps on that side).
        Forward if it can, otherwise backward, each on the shorter side: the body is a rectangle
        turning about its centre, so the longer way round (beyond 180 deg) sweeps everything the
        shorter one does and more (300 random cases: never clear where the shorter is not, but
        for the 5 deg sampling). The side returned is the one the command must turn on
        (motion.path_trajectory): the area checked is the area swept.
        """
        def clear(e):
            return CruisePlanner._clear(snap, x, y, h, e)
        short = [(float(np.arctan2(np.sin(d + (np.pi if back else 0.0) - h), np.cos(d + (np.pi if back else 0.0) - h))), back)
                 for back in (False, True)]
        for e, back in short:
            if abs(e) <= limit or clear(e):
                return e, back
        return None

    @staticmethod
    def _clear(snap, x, y, h, e):
        """Is the rotation e from heading h at (x, y) clear (geometry.rotation_is_clear)?"""
        ok, _margin = geometry.rotation_is_clear(snap.obstacle_dist, snap.origin_x, snap.origin_y,
                                                 snap.cell_size, x, y, h, e)
        return bool(ok)

    @staticmethod
    def _turns_within(polyline, ids, advance, snap, yaw, first=None):
        """
        The heading of the body on every edge of the confirmed stretch, by the rule of _turn
        (forward or backward, on the side that is clear), otherwise the confirmed stretch stops
        there. A rotation is checked when it is made on the spot: at the start beyond
        geometry.ROTATION_CHECK_MIN_DYAW_DEG, at a node beyond motion.PATH_TURN_IN_PLACE_DEG; a
        smaller one is made while walking. The same air everywhere: a corner approved ahead is
        not refused when the robot reaches it and it becomes the start. So a dead end is left
        walking backwards and the robot turns round as soon as it can. Returns (advance, where
        the stretch stops for a rotation: node id, 'start' or None, backward: one bool per edge
        of polyline, turns: one signed rotation per point of polyline, the one checked on the
        spot there, 0 = none: the command turns on that side, motion.path_trajectory).
        first: (backward, side, rotation) of the edge being walked, decided when the robot started
        it; rotation = (x, y, heading, dyaw) of the rotation checked then, or None. Kept (the rest
        of the rotation, on the same side) as long as that same rotation, at that same place, is
        still clear in the scan of now: only something new in the map changes it, not the few
        centimetres the body moves while it turns. Otherwise decided again.
        """
        n = len(polyline) - 1
        backward = [False] * max(n, 0)
        turns = [0.0] * len(polyline)
        h, s = float(yaw), 0.0
        for i in range(n):
            (ax, ay), (bx, by) = polyline[i], polyline[i + 1]
            L = float(np.hypot(bx - ax, by - ay))
            if L < 1e-6:
                backward[i] = backward[i - 1] if i else False
                continue
            d = float(np.arctan2(by - ay, bx - ax))
            start = i == 0
            limit = np.radians(geometry.ROTATION_CHECK_MIN_DYAW_DEG if start else motion.PATH_TURN_IN_PLACE_DEG)
            turn = None
            if start and first is not None:
                back, side, rot = first
                e = float(np.arctan2(np.sin(d + (np.pi if back else 0.0) - h), np.cos(d + (np.pi if back else 0.0) - h)))
                if side and np.sign(e) != side and abs(e) > np.pi / 2:
                    e -= np.copysign(2.0 * np.pi, e)            # the rest of the rotation, on its side
                if rot is None or CruisePlanner._clear(snap, *rot):
                    turn = (e, back)
            if turn is None:
                turn = CruisePlanner._turn(snap, ax, ay, h, d, limit)
            if turn is None:
                return s, ('start' if start else ids[i - 1]), backward, turns
            dyaw, backward[i] = turn
            if abs(dyaw) > limit:
                turns[i] = dyaw
            h = float(np.arctan2(np.sin(h + dyaw), np.cos(h + dyaw)))
            s += L
            if s > advance:
                break
        return advance, None, backward, turns

    def _terrain(self, confirmed, ids):
        """Worst slope and roughness over the first GAIT_LOOKAHEAD_M of the confirmed polyline
        (the robot walks less than that before the next plan)."""
        grad = rough = 0.0
        full = [tuple(map(float, p)) for p in confirmed]
        near = [tuple(map(float, p)) for p in _cut_polyline(full, GAIT_LOOKAHEAD_M)]
        for k in range(min(len(near), len(full)) - 1):
            (x1, y1), (x2, y2) = near[k], near[k + 1]
            if np.hypot(x2 - x1, y2 - y1) < 0.05:
                continue
            n1 = ids[k - 1] if 1 <= k <= len(ids) else None
            # A stretch cut short does not end on its node (the node pair would read the
            # global map cache of the whole edge).
            n2 = ids[k] if k < len(ids) and near[k + 1] == full[k + 1] else None
            lo, la, ro = self.prm.sample_terrain_between_points(x1, y1, x2, y2, node_idx1=n1, node_idx2=n2)
            grad, rough = max(grad, lo, la), max(rough, ro)
        return grad, rough


def _pose_of_scan(scan):
    """(x, y, yaw) of the body in VISION at the instant of the grid."""
    tf = get_a_tform_b(scan.proto.local_grid.transforms_snapshot, VISION_FRAME_NAME, BODY_FRAME_NAME)
    q = tf.rotation
    yaw = float(connection.yaw_of(q))
    return float(tf.position.x), float(tf.position.y), yaw


# Whole edges: an edge is walked only if it is confirmed free for its whole length, with the
# clearance of the rule (geometry.FRONTIER_CLEARANCE_M), on the scan of the cycle. The confirmed
# stretch ends at the last node reached by edges confirmed whole (the first point not free or not
# seen along the path is beyond it), not half a body + margin (0.65 m) before that point: the
# nose beyond a node matters only where the robot stops for good, at the goal, where the 0.65 m
# stay. If it stops on a node elsewhere, the edge keeps 0.30 m around it, a sharp corner is a
# rotation checked with the whole body (CruisePlanner._turns_within) and Spot's body obstacle
# avoidance is on. Only the edge the robot is already on may be confirmed in part (an obstacle
# appearing: the frontier with the nose).


def closed_edge(polyline, ids, frontier):
    """The edge (a, b) of ids (the robot's temporary node, then the path) on which the frontier
    closes polyline (their positions) for an obstacle, roughness or slope; None if it closes
    within GOAL_REACHED_TOLERANCE_M of the goal (that is the arrival) or for another reason
    (missing data, end of the path)."""
    if frontier['reason'] not in ('obstacle', 'roughness', 'slope') or len(polyline) < 2:
        return None
    if frontier['dist'] >= frontier['path_len'] - P.GOAL_REACHED_TOLERANCE_M:
        return None
    _pt, k = safe_frontier.point_along(polyline, frontier['dist'])
    if not 0 <= k < len(ids) - 1:
        return None
    return (ids[k], ids[k + 1])


def walk_advance(polyline, frontier):
    """How far along polyline (robot, nodes...) the robot may walk now (see whole edges above)."""
    allowed = safe_frontier.allowed_advance(frontier)
    if len(polyline) < 2:
        return allowed
    path_len = frontier['path_len']
    free = path_len if frontier['reason'] == 'end_of_path' else float(frontier['dist'])
    s, nodes = 0.0, []
    for a, b in zip(polyline, polyline[1:]):
        s += float(np.hypot(b[0] - a[0], b[1] - a[1]))
        if s > free + 1e-6:
            break
        nodes.append(s)
    if nodes and nodes[-1] >= path_len - 1e-6 and allowed < path_len - 1e-6:
        # The edge to the goal is free whole, but the nose beyond the goal is not confirmed
        # yet: along it as far as the frontier allows with the nose (the robot stops there).
        nodes.pop()
        return max(nodes[-1], allowed) if nodes else allowed
    if not nodes:
        return allowed          # still on the first edge, not confirmed whole: the frontier decides
    return nodes[-1]


def _cut_polyline(polyline, s):
    """The polyline from its start up to distance s along it."""
    if len(polyline) < 2:
        return list(polyline)
    end, k = safe_frontier.point_along(polyline, s)
    return list(polyline[:k + 1]) + [end]
