"""
Edge evaluation of the mission PRM (see roadmap.py): occupancy (live scan and global map),
slope with the body (live scan, global height map), weight; the refresh around the robot
during the move. The vetoes are counted in edge_stats.py.
"""

import copy

import numpy as np
from typing import Tuple, Optional
from spot_explorer.perception import geometry
from spot_explorer.perception import slopes
from spot_explorer.planning import safe_frontier


# Samples per metre with which occupancy is checked along an edge (at least 5). Every sample
# checks a disk of radius geometry.PRM_EDGE_SAFETY_MARGIN_M on the occupied cells (which are
# already within OBSTACLE_THRESHOLD of an obstacle): halfway between two samples, 10 cm apart,
# the disk still covers the line within a centimetre or two of geometry.PLAN_CLEARANCE_M.
OCCUPANCY_SAMPLES_PER_M = 10
OCCUPANCY_SAMPLES_MIN = 5

# --- Preliminary discard on the live scan ---------------------------------------------------
# The global map declares a cell occupied only after 2 confirmations, so at the first scan of a
# place it knows nothing yet. An edge is discarded first if one of its samples (every 10 cm)
# falls on a cell seen in the current scan with obstacle_distance below LIVE_PREFILTER_OD_M and
# not under the robot's body.
#   - The threshold is the frontier distance: it removes the edges the frontier would refuse.
#   - From a tight spot the exit edges pass near obstacles; the frontier allows them (in the
#     first metre it is enough not to get closer, see FRONTIER_ESCAPE_DIST_M), so the threshold
#     must not be higher than the frontier's.
#   - It is a vectorized read, cheap, made before the slope, and redone at every refresh.
# None = disabled.
LIVE_PREFILTER_OD_M = geometry.FRONTIER_CLEARANCE_M

# Radius within which refresh_local_edge_weights re-evaluates the edges during the move; outside
# it the edges keep the weights of the last evaluation. None = the whole scan window: every edge
# the robot sees is updated, and the incremental refresh keeps the profiles already computed,
# so the work is mostly the edges entering the window.
REFRESH_RADIUS_M = None

# Settled edges (the colleagues' idea, 28-11: update only what is new, take what was already seen
# well as good). True: an edge evaluated on the live scan with its centre line seen at least
# SETTLE_COVERAGE, from at most SETTLE_NEAR_M (robot to the edge middle), is not evaluated again
# at the next refreshes -- neither occupancy nor slope -- unless the occupancy of the global map
# changes near it (a cell turning obstacle or free within DIRTY_MARGIN_M), or it touches the
# robot node. The live discard of the valid edges on the scan just made still applies to it.
# False: every edge of the window is checked at every refresh (the profile kept, see below).
SETTLED_EDGES = False
SETTLE_COVERAGE = 0.9
SETTLE_NEAR_M = 1.5

# Slope once (the costly part of an edge): True = the slope profile of an edge is computed the
# first time the scan sees it and kept for the rest of the mission, even when it is seen better
# later (REFRESH_COVERAGE_GAIN / REFRESH_CLOSER_M are not used); occupancy and weight are still
# evaluated as usual. False = the profile is recomputed when the scan sees the edge better.
SLOPE_ONCE = False

# Incremental refresh: an edge already evaluated on the live scan keeps its slope profile until
# the scan sees it better: centre-line coverage (edge extended by half a body) up by
# REFRESH_COVERAGE_GAIN, or the robot REFRESH_CLOSER_M closer to the edge middle than at the last
# evaluation (heights read from close by are the reliable ones). Occupancy and the live discard
# are redone at every refresh anyway: they are cheap and something can enter the edge later. An
# edge left as the evaluation found it (validity and weight) is not touched.

# One rule for graph and frontier: in the scan window an edge is discarded by the live scan with
# the rule of the safe frontier (safe_frontier.sample_flags: obstacle with the filter hysteresis,
# roughness veto, the exemptions under the body and next to the robot), on the same samples (one
# per cell, FRONTIER_SAMPLE_STEP_M, from both ends), so the planner cannot propose a stretch the
# frontier then refuses. Where the scan sees, the global map does not decide. What the scan has
# not seen does not discard the edge: the frontier stops there ('end_of_data') and the robot
# looks again. Needs the snapshot (set_live_snapshot); with only the raw arrays (attempt start)
# the preliminary discard above is used.
# The threshold of that rule: the same as the frontier, one threshold with the margin inside it.
FRONTIER_EDGES_CLEARANCE_M = geometry.FRONTIER_CLEARANCE_M
_EXEMPT_R_M = max(geometry.FRONTIER_ROBOT_RADIUS_M,
                  float(np.hypot(geometry.ROBOT_HALF_LENGTH_M, geometry.ROBOT_HALF_WIDTH_M))) + 0.01

REFRESH_COVERAGE_GAIN = 0.15
REFRESH_CLOSER_M = 0.5


def body_slope(prof):
    """
    (long, lat, has) to use for veto, cost and gait, given the result of
    compute_arc_slope_profile: with 6 values (body=True) those with the body (the worse of
    edge and edge extended by half a body, see slopes._body_slope); with 3 values those of
    the edge. If the edge has no data of its own the edge values remain: the extension does
    not turn an edge never seen into a measured one.
    """
    if prof[2] and len(prof) == 6:
        return prof[3], prof[4], True
    return prof[0], prof[1], prof[2]


# Local graph update (see mission_graph.MissionGraph.add_edges_to_prm). At the attempt start
# only the edges near the areas with new data since the last evaluation are re-evaluated
# (dirty_rects: the scan windows, the only place where the maps change).
# DIRTY_MARGIN_M is how far the evaluation of an edge reads data beyond its rectangle:
# half a body beyond the ends, lateral slope slice, occupancy margin, plus
# a decimetre of safety. Reducing it breaks the equality with the full build
# (test_replay.py checks it).
DIRTY_MARGIN_M = (slopes.ARC_BODY_EXTENSION_M + slopes.LATERAL_SLICE_HALF_WIDTH_M
                  + geometry.PRM_EDGE_SAFETY_MARGIN_M + 0.10)


# The robot as a temporary node of the graph (connect_point): an id no real node has.
TEMP_NODE = -1
TEMP_ON_NODE_M = 0.02          # closer than this to a node, the robot is on it
# What connect_point leaves as it was (edge_stats and the refresh's log counts).
_GRAPH_STATS = ('live_veto_last', 'veto_count_occupancy', 'veto_count_longitudinal', 'veto_count_lateral',
                'vetoed_arcs_longitudinal', 'vetoed_arcs_lateral', 'vetoed_arcs_occupancy', 'max_slope_seen',
                'slope_flip_count', '_slope_log_pending', 'slope_source_counts', 'last_slope_source')


class _LiveEval:
    """Last live evaluation of an edge (incremental refresh): node positions, centre-line
    coverage and robot distance from the edge middle at that moment, slope profile, and the
    validity and weight it left in the graph."""
    __slots__ = ('xy_a', 'xy_b', 'cov', 'mid_d', 'prof', 'valid', 'weight')

    def __init__(self, xy_a, xy_b, cov, mid_d, prof, valid, weight):
        self.xy_a, self.xy_b, self.cov, self.mid_d = xy_a, xy_b, cov, mid_d
        self.prof, self.valid, self.weight = prof, valid, weight


class _SlopeCache(dict):
    """The global slope cache (dict edge -> profile) that remembers the keys added since the
    last look (new_keys), so the stale-entry index takes every edge once, when it enters
    (see _sync_slope_index)."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.new_keys = list(self.keys())
        self.cleared = True

    def __setitem__(self, key, value):
        if key not in self:
            self.new_keys.append(key)
        super().__setitem__(key, value)

    def clear(self):
        super().clear()
        self.new_keys = []
        self.cleared = True


class EdgeEvaluation:
    """Mixin of roadmap.PRM: occupancy, slope and weight of the edges."""

    def _init_edge_evaluation(self):
        # Live local grid of the current scan (see update_local_grid_data)
        self.current_grad_2d = None
        self.current_rough_2d = None
        self.current_terrain_2d = None  # corrected heights of the scan, for the edge slope
        self.current_valid_2d = None    # reliable cells: filled heights do not enter the slope
        self._plane_field = None        # see _live_plane_field
        self.grid_origin_x = None
        self.grid_origin_y = None
        self.cell_size = None
        # Live scan for the preliminary discard (see LIVE_PREFILTER_OD_M and
        # set_live_obstacles). None = no scan: no discard.
        self.live_obstacles = None
        self.live_snap = None         # filtered snapshot of the cycle (set_live_snapshot)
        self.live_veto_last = 0       # edges discarded by the scan at the last call
        self.live_prune_last = 0      # valid edges outside the radius removed at the last refresh

        # Global height map (global_maps.GlobalTerrainGrid): slope of the edges outside
        # the current window but already seen before (see set_global_terrain_map).
        self.global_terrain_map = None
        # Cache of the slope from the global map, per edge: an entry stays valid as long as the
        # map does not change near the edge (see _sync_global_slope_cache).
        self._gslope_cache = _SlopeCache()
        self._gslope_map_id = None
        self._gslope_seen_updates = 0

        # Areas (xmin, xmax, ymin, ymax) with new data since the last edge evaluation:
        # see DIRTY_MARGIN_M and mission_graph.MissionGraph.add_edges_to_prm(incremental=True).
        self.dirty_rects = []
        self.hazards_seen = 0         # hazards of the global map already applied (mission_graph)

        # Incremental refresh: per edge, the last live evaluation (see _LiveEval), and the
        # counts of the last refresh (recomputed, reused profile, untouched).
        self._live_eval = {}
        self.refresh_counts_last = (0, 0, 0)

    def set_global_terrain_map(self, global_terrain_map):
        """
        Inject the persistent global height map (global_maps.GlobalTerrainGrid).
        To be called once the object exists (typically right after creating or
        retrieving it in the mission code) -- it can be called more than once, it is
        idempotent, it only updates the reference.
        """
        self.global_terrain_map = global_terrain_map

    def update_local_grid_data(self, grad_values_2d, rough_values_2d, grid_origin_x, grid_origin_y, cell_size,
                               terrain_values_2d=None, valid_2d=None):
        """
        Temporarily store the current local map of gradients, roughness and (optionally)
        raw terrain heights (already corrected, see correct_terrain) to allow accurate
        sampling of the edges -- including the dense per-edge slope profile computed
        directly from the real heights.
        """
        self.current_grad_2d = grad_values_2d
        self.current_rough_2d = rough_values_2d
        self.current_terrain_2d = terrain_values_2d
        # reliable cells (is_valid of correct_terrain): filled heights do not enter
        # the slope profile -- see slopes.compute_arc_slope_profile
        self.current_valid_2d = valid_2d
        self._plane_field = None          # computed at the first use
        self.grid_origin_x = grid_origin_x
        self.grid_origin_y = grid_origin_y
        self.cell_size = cell_size
        self.dirty_rects.extend(self.live_rects())

    def live_rects(self):
        """Rectangles covered by the current live data (local grid and obstacle scan)."""
        out = []
        if self.current_grad_2d is not None and self.grid_origin_x is not None and self.cell_size:
            nr, nc = np.shape(self.current_grad_2d)[:2]
            out.append((float(self.grid_origin_x), float(self.grid_origin_x + nc * self.cell_size),
                        float(self.grid_origin_y), float(self.grid_origin_y + nr * self.cell_size)))
        lo = self.live_obstacles
        if lo is not None:
            nr, nc = lo['od'].shape[:2]
            out.append((lo['ox'], lo['ox'] + nc * lo['cs'], lo['oy'], lo['oy'] + nr * lo['cs']))
        return out

    def set_live_obstacles(self, obstacle_dist_2d, seen_2d, origin_x, origin_y, cell_size,
                           robot_x, robot_y, robot_yaw=None):
        """
        The scan just made, for the preliminary edge discard (see
        LIVE_PREFILTER_OD_M). 2D arrays (num_y, num_x), row = y. obstacle_dist_2d: in the
        navigation loop the filtered one from the frontier snapshot (median + hysteresis); at
        the start of the attempt the raw one. seen_2d: cells seen by the sensor.
        """
        self.live_snap = None             # set_live_snapshot sets it after this call
        if obstacle_dist_2d is None:
            self.live_obstacles = None
            return
        od = np.asarray(obstacle_dist_2d, dtype=np.float64)
        seen = (np.ones(od.shape, dtype=bool) if seen_2d is None
                else np.asarray(seen_2d, dtype=bool).reshape(od.shape))
        self.live_obstacles = {
            'od': od, 'seen': seen, 'ox': float(origin_x), 'oy': float(origin_y),
            'cs': float(cell_size), 'rx': float(robot_x), 'ry': float(robot_y),
            'yaw': None if robot_yaw is None else float(robot_yaw)}
        nr, nc = od.shape[:2]
        self.dirty_rects.append((float(origin_x), float(origin_x + nc * cell_size),
                                 float(origin_y), float(origin_y + nr * cell_size)))

    def set_live_snapshot(self, snap):
        """The filtered snapshot of this cycle (safe_frontier.GridSnapshot): live discard of the
        edges with the frontier's rule."""
        self.set_live_obstacles(snap.obstacle_dist, snap.seen, snap.origin_x, snap.origin_y,
                                snap.cell_size, snap.robot_x, snap.robot_y, snap.robot_yaw)
        self.live_snap = snap

    def _frontier_blocked_xy(self, xy1, xy2, d):
        """For each edge (ends xy1, xy2, length d) True if the rule of the
        frontier (safe_frontier.sample_flags) finds an obstacle or a roughness veto on its
        samples, taken as the frontier takes them on a segment, from either end."""
        snap = self.live_snap
        thr = FRONTIER_EDGES_CLEARANCE_M
        step = geometry.FRONTIER_SAMPLE_STEP_M
        out = np.zeros(len(d), dtype=bool)
        ns = np.maximum(1, np.ceil(d / step).astype(np.int64))
        for m in np.unique(ns):
            sel = np.nonzero(ns == m)[0]
            t = np.append(np.arange(int(m)) / int(m), 1.0)
            hit = np.zeros(len(sel), dtype=bool)
            for a, b in ((xy1, xy2), (xy2, xy1)):
                todo = np.nonzero(~hit)[0]            # an edge blocked one way is blocked
                if todo.size == 0:
                    break
                e = sel[todo]
                sx = a[e, 0, None] + t[None, :] * (b[e, 0] - a[e, 0])[:, None]
                sy = a[e, 1, None] + t[None, :] * (b[e, 1] - a[e, 1])[:, None]
                # Same outcome as sample_flags on every sample, cheaper: the cells first
                # (obstacle, hysteresis, roughness); the exemptions under the body and next to
                # the robot exist only within _EXEMPT_R_M of it, so only there sample_flags.
                rows, cols, inside = safe_frontier._cells(snap, sx, sy)
                cell_bad = snap.obstacle_dist[rows, cols] < thr
                if snap.blocked_latch is not None:
                    cell_bad |= snap.blocked_latch[rows, cols]
                cell_bad = inside & (cell_bad | snap.rough_veto[rows, cols])
                if not cell_bad.any():
                    continue
                near = cell_bad & (np.hypot(sx - snap.robot_x, sy - snap.robot_y) <= _EXEMPT_R_M)
                bad = cell_bad & ~near
                if near.any():
                    i, j = np.nonzero(near)
                    f = safe_frontier.sample_flags(snap, sx[i, j], sy[i, j], thr)
                    bad[i, j] = f[6] | f[7]
                hit[todo] |= bad.any(axis=1)
            out[sel] = hit
        return out

    def _live_blocked_samples(self, sx, sy):
        """
        Samples (arrays of any shape) -> True where the live scan says "here the robot's
        flank enters an obstacle": cell inside the window, seen, with obstacle_distance
        below LIVE_PREFILTER_OD_M, outside the body rectangle.
        """
        lo = self.live_obstacles
        if lo is None or LIVE_PREFILTER_OD_M is None:
            return np.zeros(np.shape(sx), dtype=bool)
        od = lo['od']
        ny, nx = od.shape
        cols = np.floor((sx - lo['ox']) / lo['cs']).astype(np.int64)
        rows = np.floor((sy - lo['oy']) / lo['cs']).astype(np.int64)
        inside = (rows >= 0) & (rows < ny) & (cols >= 0) & (cols < nx)
        rows = np.clip(rows, 0, ny - 1)
        cols = np.clip(cols, 0, nx - 1)
        v = od[rows, cols]
        hit = inside & lo['seen'][rows, cols] & np.isfinite(v) & (v < LIVE_PREFILTER_OD_M)
        dx, dy = sx - lo['rx'], sy - lo['ry']
        if lo['yaw'] is None:
            body = np.hypot(dx, dy) <= geometry.ROBOT_HALF_WIDTH_M
        else:
            c, s = np.cos(lo['yaw']), np.sin(lo['yaw'])
            body = ((np.abs(c * dx + s * dy) <= geometry.ROBOT_HALF_LENGTH_M)
                    & (np.abs(-s * dx + c * dy) <= geometry.ROBOT_HALF_WIDTH_M))
        return hit & ~body

    def _live_blocked_many(self, pairs):
        """[(idx1, idx2, dist), ...] -> bool array: edge discarded by the live scan."""
        n_pairs = len(pairs)
        out = np.zeros(n_pairs, dtype=bool)
        if n_pairs == 0 or self.live_obstacles is None or LIVE_PREFILTER_OD_M is None:
            return out
        xy1 = np.array([self.nodes[p[0]] for p in pairs], dtype=np.float64)
        xy2 = np.array([self.nodes[p[1]] for p in pairs], dtype=np.float64)
        d = np.array([p[2] for p in pairs], dtype=np.float64)
        return self._live_blocked_xy(xy1, xy2, d)

    def _live_blocked_xy(self, xy1, xy2, d):
        """_live_blocked_many on the arrays of the ends (N, 2) and of the lengths (N)."""
        out = np.zeros(len(d), dtype=bool)
        if len(d) == 0 or self.live_obstacles is None or LIVE_PREFILTER_OD_M is None:
            return out
        if getattr(self, 'live_snap', None) is not None:
            return self._frontier_blocked_xy(xy1, xy2, d)
        ns = np.maximum(OCCUPANCY_SAMPLES_MIN,
                        np.ceil(d * OCCUPANCY_SAMPLES_PER_M).astype(np.int64) + 1)
        for m in np.unique(ns):
            sel = np.nonzero(ns == m)[0]
            t = np.arange(int(m)) / (int(m) - 1)
            sx = xy1[sel, 0, None] + t[None, :] * (xy2[sel, 0] - xy1[sel, 0])[:, None]
            sy = xy1[sel, 1, None] + t[None, :] * (xy2[sel, 1] - xy1[sel, 1])[:, None]
            out[sel] = self._live_blocked_samples(sx, sy).any(axis=1)
        return out

    def live_prune_valid_edges(self, skip_keys=()):
        """
        Preliminary discard on the edges already valid that the refresh does not re-evaluate
        (outside REFRESH_RADIUS_M but inside the scan window): an edge crossing an obstacle just
        seen does not stay valid until the robot gets closer.
        They are only removed from the graph (validity False): at the next full evaluation they
        come back if the data says so. Returns how many edges it removed.
        """
        lo = self.live_obstacles
        if lo is None or LIVE_PREFILTER_OD_M is None:
            return 0
        ny, nx = lo['od'].shape
        x0, y0 = lo['ox'], lo['oy']
        x1, y1 = x0 + nx * lo['cs'], y0 + ny * lo['cs']
        reach = self.max_edge_length
        return self._live_prune(skip_keys, x0, x1, y0, y1, reach)

    def _live_prune(self, skip_keys, x0, x1, y0, y1, reach):
        """live_prune_valid_edges on the node arrays: the nodes near the window picked in one
        go, lengths and samples on arrays (np.hypot as edge by edge: same numbers). The order
        of the candidates does not change the outcome: every edge is judged on its own."""
        ids, xy, _nb = self._node_arrays()
        if not ids:
            return 0
        pos = self._node_pos()
        near = np.nonzero((x0 - reach <= xy[:, 0]) & (xy[:, 0] <= x1 + reach)
                          & (y0 - reach <= xy[:, 1]) & (xy[:, 1] <= y1 + reach))[0].tolist()
        ia, ib = [], []
        trav = self.traversed_edges
        for i in near:
            a = ids[i]
            for b, _w in self.edges.get(a, ()):
                if b <= a or (a, b) in skip_keys or (a, b) in trav:
                    continue
                ia.append(i)
                ib.append(pos[b])
        if not ia:
            return 0
        xy1, xy2 = xy[ia], xy[ib]
        d = np.hypot(xy2[:, 0] - xy1[:, 0], xy2[:, 1] - xy1[:, 1])
        flags = self._live_blocked_xy(xy1, xy2, d)
        n = 0
        for k in np.nonzero(flags)[0].tolist():
            a, b = ids[ia[k]], ids[ib[k]]
            self.edge_validity[(a, b)] = False
            self.edges[a] = [(q, w) for q, w in self.edges.get(a, []) if q != b]
            self.edges[b] = [(q, w) for q, w in self.edges.get(b, []) if q != a]
            self._record_occupancy_veto((a, b))
            n += 1
        return n

    def _node_pos(self):
        """{node id: row in the node arrays} (see _node_arrays)."""
        ids, _xy, nb = self._node_arrays()
        pos = nb.get('pos')
        if pos is None:
            pos = nb['pos'] = {n: i for i, n in enumerate(ids)}
        return pos

    def refresh_local_edge_weights(self, global_map=None, edge_safety_margin: float = 0.05):
        """
        Re-evaluate from scratch (occupancy, slope, weight) the edges within REFRESH_RADIUS_M of
        the robot that have at least one end in the scan window, including those discarded
        before: an edge removed for a noisy reading becomes valid again as soon as the data
        says so, and an edge crossing a wall just seen towards a distant node is re-examined
        at once. The edges travelled by the robot (traversed_edges) are not touched. Returns
        the re-evaluated nodes.
        """
        if self.current_grad_2d is None or self.grid_origin_x is None or self.cell_size is None:
            return set()

        local_nodes = self._refresh_nodes()
        pairs = self._refresh_pairs(local_nodes)
        n_settled = 0
        if SETTLED_EDGES:
            pairs, n_settled = self._without_settled(pairs, global_map)
        self.settled_last = n_settled
        self._sync_global_slope_cache()

        # Occupancy of all pairs in one go (outcome identical to _occupancy_blocked)
        # and global slope cache filled where there is certainly no data.
        use_occ = global_map is not None and edge_safety_margin > 0.0
        occ_flags = (self._occupancy_blocked_many(pairs, global_map, edge_safety_margin)
                     if use_occ else np.zeros(len(pairs), dtype=bool))
        self._prefill_global_slope_nodata(pairs)

        # Live slopes of all the pairs to evaluate in one go (same numbers as the
        # edge-by-edge computation). Those _refresh_edge does not evaluate are skipped: discarded for
        # occupancy, blocked up close, travelled by the robot (if one of the latter turns out
        # to need re-evaluation, its profile is computed edge by edge).
        live_profs = [None] * len(pairs)
        reuse, cov, mid_d = self._reusable_profiles(pairs, occ_flags)
        if pairs:
            skip = np.array([bool(o) or r is not None or (min(a, b), max(a, b)) in self.tracker_blocked_edges
                             or (min(a, b), max(a, b)) in self.traversed_edges
                             for (a, b, _d), o, r in zip(pairs, occ_flags, reuse)], dtype=bool)
            live_profs = self.precompute_arc_slopes(pairs, skip=skip)

        self._refresh_pairs_loop(pairs, occ_flags, live_profs, reuse, cov, mid_d, global_map)

        # The valid edges of the window outside the refresh radius at least go through the
        # preliminary discard on the live scan (live_prune_valid_edges).
        done = {(min(a, b), max(a, b)) for a, b, _d in pairs}
        self.live_prune_last = self.live_prune_valid_edges(skip_keys=done)
        self.flush_slope_log("refresh")

        return set(local_nodes)

    def connect_point(self, x: float, y: float, global_map=None, edge_safety_margin: float = 0.05):
        """
        The robot at (x, y) as the temporary node TEMP_NODE, linked to every node within edge
        reach (as _refresh_pairs, without the minimum length: the robot may be next to a node)
        with the checks and the cost of the refresh (_occupancy_blocked_many,
        precompute_arc_slopes, _refresh_edge): the search can start from where the robot is,
        halfway along an edge or beside it. A node under the robot (closer than
        TEMP_ON_NODE_M) is linked at no cost. Until remove_point; the graph keeps no trace.
        """
        self.remove_point()
        ids, xy, _nb = self._node_arrays()
        reach = min(self.connection_radius, self.max_edge_length)
        d = np.hypot(xy[:, 0] - x, xy[:, 1] - y) if len(ids) else np.empty(0)
        js = np.nonzero(d <= reach)[0]
        on = [ids[j] for j in js if d[j] < TEMP_ON_NODE_M]
        pairs = [(TEMP_NODE, ids[j], float(d[j])) for j in js if d[j] >= TEMP_ON_NODE_M]
        self.nodes[TEMP_NODE] = (float(x), float(y))
        self.node_gradients[TEMP_NODE] = self.node_roughness[TEMP_NODE] = 0.0
        self.edges[TEMP_NODE] = []
        self._temp_links = [p[1] for p in pairs] + on
        for n in on:
            self._set_edge(TEMP_NODE, n, 0.0)
        if not pairs:
            return
        # The links are not graph edges: the graph statistics stay as the refresh left them.
        kept = {k: copy.copy(getattr(self, k)) for k in _GRAPH_STATS if hasattr(self, k)}
        use_occ = global_map is not None and edge_safety_margin > 0.0
        occ = (self._occupancy_blocked_many(pairs, global_map, edge_safety_margin) if use_occ
               else self._live_blocked_many(pairs))
        profs = self.precompute_arc_slopes(pairs, skip=occ)
        for (a, b, dist), o, prof in zip(pairs, occ, profs):
            self._refresh_edge(a, b, dist, global_map, o, prof)
        for k, v in kept.items():
            setattr(self, k, v)

    def remove_point(self):
        """Take the temporary node of connect_point out of the graph, with its edges."""
        if TEMP_NODE not in self.nodes:
            return
        for n in getattr(self, '_temp_links', ()):
            if n in self.edges:
                self.edges[n] = [(m, w) for m, w in self.edges[n] if m != TEMP_NODE]
            key = (min(TEMP_NODE, n), max(TEMP_NODE, n))
            for dct in (self.edge_validity, self.edge_slope_info, self._gslope_cache, self._live_eval):
                if key in dct:
                    dict.__delitem__(dct, key)
        for dct in (self.nodes, self.edges, self.node_gradients, self.node_roughness):
            dct.pop(TEMP_NODE, None)
        self._temp_links = []

    def _refresh_pairs_loop(self, pairs, occ_flags, live_profs, reuse, cov, mid_d, global_map):
        """The edge by edge part of refresh_local_edge_weights."""
        n_new = n_reused = n_untouched = 0
        for i, ((idx1, idx2, dist), occ_flag, live_prof) in enumerate(zip(pairs, occ_flags, live_profs)):
            ev = reuse[i]
            if ev is not None:
                key = (min(idx1, idx2), max(idx1, idx2))
                if (self.edge_validity.get(key) == ev.valid
                        and self._edge_weight(idx1, idx2) == ev.weight):
                    n_untouched += 1
                    continue          # as the last evaluation left it: nothing to redo
                n_reused += 1
                live_prof = ev.prof
            prof = self._refresh_edge(idx1, idx2, dist, global_map, occ_flag, live_prof)
            if prof is not None:
                if ev is None:
                    n_new += 1
                key = (min(idx1, idx2), max(idx1, idx2))
                self._live_eval[key] = _LiveEval(
                    self.nodes[idx1], self.nodes[idx2],
                    float(cov[i]) if ev is None else ev.cov,
                    float(mid_d[i]) if ev is None else ev.mid_d,
                    prof, self.edge_validity.get(key), self._edge_weight(idx1, idx2))
        self.refresh_counts_last = (n_new, n_reused, n_untouched)

    def _node_arrays(self):
        """(ids, xy) of all the nodes in the order of self.nodes, rebuilt only
        when a node is added (roadmap.PRM.add_node: nodes_version); the nodes never move."""
        key = (getattr(self, 'nodes_version', 0), len(self.nodes))
        c = getattr(self, '_node_arrays_cache', None)
        if c is None or c[0] != key:
            ids = list(self.nodes.keys())
            xy = np.array([self.nodes[i] for i in ids], dtype=np.float64) if ids else np.empty((0, 2))
            c = self._node_arrays_cache = (key, ids, xy, {})
        return c[1], c[2], c[3]

    def _refresh_nodes(self):
        """The nodes in the scan window and within REFRESH_RADIUS_M of the robot node (if unknown,
        of the centre of the window, which is the robot anyway), from the node arrays."""
        num_rows, num_cols = self.current_grad_2d.shape
        ids, xy, _nb = self._node_arrays()
        if not ids:
            return []
        col = np.floor((xy[:, 0] - self.grid_origin_x) / self.cell_size)
        row = np.floor((xy[:, 1] - self.grid_origin_y) / self.cell_size)
        keep = (row >= 0) & (row < num_rows) & (col >= 0) & (col < num_cols)
        if REFRESH_RADIUS_M is not None:
            if self.robot_node is not None and self.robot_node in self.nodes:
                center = self.nodes[self.robot_node]
            else:
                center = (self.grid_origin_x + num_cols * self.cell_size / 2.0,
                          self.grid_origin_y + num_rows * self.cell_size / 2.0)
            keep &= ~(np.hypot(xy[:, 0] - center[0], xy[:, 1] - center[1]) > REFRESH_RADIUS_M)
        return [ids[i] for i in np.nonzero(keep)[0]]

    def _without_settled(self, pairs, global_map):
        """SETTLED_EDGES: the pairs to evaluate (those not settled, see SETTLED_EDGES) and how
        many were left as they are."""
        changes = getattr(global_map, 'occ_changes', None) if global_map is not None else None
        seen = getattr(self, '_occ_changes_seen', 0)
        new = changes[seen:] if changes else []
        self._occ_changes_seen = len(changes) if changes else 0
        changed_xy = None
        if new:
            k = np.array(new, dtype=np.float64)
            changed_xy = (k + 0.5) * global_map.resolution
        cand = []                       # indices of the pairs that may be settled, with their edge
        for i, (a, b, _d) in enumerate(pairs):
            key = (min(a, b), max(a, b))
            ev = self._live_eval.get(key)
            if (ev is not None and a != self.robot_node and b != self.robot_node
                    and ev.cov >= SETTLE_COVERAGE and ev.mid_d <= SETTLE_NEAR_M
                    and ev.xy_a == self.nodes[key[0]] and ev.xy_b == self.nodes[key[1]]
                    and self.edge_validity.get(key) == ev.valid
                    and self._edge_weight(a, b) == ev.weight):
                cand.append((i, ev))
        settled = np.zeros(len(pairs), dtype=bool)
        if cand:
            idx = np.array([i for i, _ev in cand], dtype=np.int64)
            ok = np.ones(len(cand), dtype=bool)
            if changed_xy is not None:
                e = np.array([(*ev.xy_a, *ev.xy_b) for _i, ev in cand], dtype=np.float64)
                m = DIRTY_MARGIN_M
                x0, x1 = np.minimum(e[:, 0], e[:, 2]) - m, np.maximum(e[:, 0], e[:, 2]) + m
                y0, y1 = np.minimum(e[:, 1], e[:, 3]) - m, np.maximum(e[:, 1], e[:, 3]) + m
                for c in range(0, len(changed_xy), 256):        # an obstacle that changed near it
                    cx, cy = changed_xy[c:c + 256, 0], changed_xy[c:c + 256, 1]
                    near = ((cx[None, :] >= x0[:, None]) & (cx[None, :] <= x1[:, None])
                            & (cy[None, :] >= y0[:, None]) & (cy[None, :] <= y1[:, None]))
                    ok &= ~near.any(axis=1)
            settled[idx[ok]] = True
        keep = [p for p, st in zip(pairs, settled) if not st]
        n_settled = int(settled.sum())
        return keep, n_settled

    def _refresh_pairs(self, local_nodes):
        """[(idx1, idx2, dist)]: every pair of nodes at edge distance with idx1 local, each pair
        once. The neighbours of every node are computed once and kept until a node is added."""
        ids, xy, nb = self._node_arrays()
        reach = min(self.connection_radius, self.max_edge_length)
        lim = (self.min_edge_length, reach)
        if nb.get('lim') != lim:
            nb.clear()
            nb['lim'] = lim
        local_set = set(local_nodes)
        pairs = []
        for idx1 in local_nodes:
            lst = nb.get(idx1)
            if lst is None:
                x1, y1 = self.nodes[idx1]
                d_all = np.hypot(xy[:, 0] - x1, xy[:, 1] - y1)
                js = np.nonzero((d_all >= self.min_edge_length) & (d_all <= reach))[0]
                lst = nb[idx1] = [(ids[j], float(d_all[j])) for j in js]
            for idx2, d in lst:
                if idx2 == idx1 or (idx2 in local_set and idx2 < idx1):
                    continue
                pairs.append((idx1, idx2, d))
        return pairs

    def _reusable_profiles(self, pairs, occ_flags):
        """Incremental refresh: for each pair the _LiveEval whose profile still holds (no
        better data since), otherwise None; with the coverage and the robot distance of
        now, to store with a new evaluation."""
        n = len(pairs)
        if n == 0:
            return [None] * n, np.zeros(n), np.zeros(n)
        cov = self._live_coverage_many(pairs)
        lo = self.live_obstacles
        if lo is not None:
            rx, ry = lo['rx'], lo['ry']
        elif self.robot_node in self.nodes:
            rx, ry = self.nodes[self.robot_node]
        else:
            rx = ry = None
        xy1 = np.array([self.nodes[p[0]] for p in pairs], dtype=np.float64)
        xy2 = np.array([self.nodes[p[1]] for p in pairs], dtype=np.float64)
        mid_d = (np.hypot(0.5 * (xy1[:, 0] + xy2[:, 0]) - rx, 0.5 * (xy1[:, 1] + xy2[:, 1]) - ry)
                 if rx is not None else np.full(n, np.inf))
        reuse = [None] * n
        for i, ((a, b, _d), occ) in enumerate(zip(pairs, occ_flags)):
            if occ:
                continue
            ev = self._live_eval.get((min(a, b), max(a, b)))
            if ev is None or ev.xy_a != self.nodes[min(a, b)] or ev.xy_b != self.nodes[max(a, b)]:
                continue              # never evaluated live, or the node moved
            if not SLOPE_ONCE and (cov[i] >= ev.cov + REFRESH_COVERAGE_GAIN
                                   or mid_d[i] <= ev.mid_d - REFRESH_CLOSER_M):
                continue              # better data now: it is recomputed
            reuse[i] = ev
        return reuse, cov, mid_d

    def _live_coverage_many(self, pairs):
        """Fraction of the centre line (edge extended by half a body on each side, one
        sample per cell) on reliable cells of the live grid, for each pair."""
        out = np.zeros(len(pairs))
        if self.current_terrain_2d is None or self.cell_size is None:
            return out
        ext = slopes.ARC_BODY_EXTENSION_M
        xy1 = np.array([self.nodes[p[0]] for p in pairs], dtype=np.float64)
        xy2 = np.array([self.nodes[p[1]] for p in pairs], dtype=np.float64)
        d = np.maximum(np.hypot(*(xy2 - xy1).T), 1e-9)
        u = (xy2 - xy1) / d[:, None]
        a = xy1 - ext * u
        L = d + 2 * ext
        ns = np.floor(L / self.cell_size).astype(np.int64) + 1
        for m in np.unique(ns):
            sel = np.nonzero(ns == m)[0]
            t = np.linspace(0.0, 1.0, int(m))
            sx = a[sel, 0, None] + t[None, :] * (L[sel] * u[sel, 0])[:, None]
            sy = a[sel, 1, None] + t[None, :] * (L[sel] * u[sel, 1])[:, None]
            _h, inside = slopes._gather_heights(self.current_terrain_2d, self.grid_origin_x,
                                                self.grid_origin_y, self.cell_size, sx, sy,
                                                valid_2d=self.current_valid_2d)
            out[sel] = inside.mean(axis=1)
        return out

    def _edge_weight(self, idx1, idx2):
        """Weight of the edge in the graph, None if it is not there."""
        return next((w for n, w in self.edges.get(idx1, ()) if n == idx2), None)

    def _set_edge(self, idx1, idx2, weight):
        """Put edge idx1-idx2 in both neighbour lists with this weight (at the end), or take it
        out of both (weight None)."""
        self.edges[idx1] = [(n, w) for n, w in self.edges.get(idx1, []) if n != idx2]
        self.edges[idx2] = [(n, w) for n, w in self.edges.get(idx2, []) if n != idx1]
        if weight is not None:
            self.edges[idx1].append((idx2, weight))
            self.edges[idx2].append((idx1, weight))

    def _refresh_edge(self, idx1, idx2, dist, global_map, occ_blocked, live_prof):
        """
        Re-evaluate one edge of the refresh: occ_blocked is the occupancy outcome already
        computed, live_prof the slope profile computed in batch (None = computed here).
        Returns the slope profile used (None if not computed).
        """
        key = (min(idx1, idx2), max(idx1, idx2))
        if key in self.tracker_blocked_edges:
            return None  # block confirmed up close (safe frontier) -- never recreated
        if key in self.traversed_edges:
            if self._traversed_edge_ok(idx1, idx2, global_map):
                return None  # travelled by the robot: free by construction
            self.traversed_edges.discard(key)   # now crosses the spot of a fall

        old_valid = self.edge_validity.get(key)  # None if the edge had never been evaluated before
        prof = (0.0, 0.0, False)
        blocked = bool(occ_blocked)
        if blocked:
            self._record_occupancy_veto(key)
        else:
            # A single terrain reading; veto and cost use the same value, the one
            # with the body (see body_slope and slopes.ARC_BODY_EXTENSION_M).
            x1, y1 = self.nodes[idx1]
            x2, y2 = self.nodes[idx2]
            prof = (live_prof if live_prof is not None
                    else self.compute_arc_slope_profile(x1, y1, x2, y2, body=True))
            long_slope, lat_slope, has_slope_data = body_slope(prof)
            if has_slope_data:
                self.edge_slope_info[key] = (long_slope, lat_slope)  # for visualization, no recomputation
                if self._record_slope_veto(key, long_slope, lat_slope):
                    blocked = True

                # --- Diagnostics only: an edge near the threshold that changes state between two
                # consecutive refreshes may indicate oscillation due to sensor noise
                # rather than a real change in the terrain -- it does not affect
                # any decision, it only serves to bring it out in the logs.
                near_thresh = slopes.SLOPE_THRESHOLD * (1.0 - slopes.NEAR_THRESHOLD_MARGIN_FRACTION)
                is_near_threshold = (long_slope >= near_thresh) or (lat_slope >= near_thresh)
                if is_near_threshold and old_valid is not None and old_valid != (not blocked):
                    self.slope_flip_count += 1
                    self._slope_pending()['flip'] += 1

        if blocked:
            self.edge_validity[key] = False
            self._set_edge(idx1, idx2, None)
        else:
            # The live profile is already computed (even when it says "no data"):
            # it is not redone inside the weight computation.
            self._set_edge(idx1, idx2, self._compute_edge_weight(idx1, idx2, dist, precomputed_slope=prof))
            self.edge_validity[key] = True
        # The slope profile used, for the incremental refresh (None if it was not computed: the
        # edge was blocked by occupancy).
        return None if bool(occ_blocked) else prof

    def compute_arc_slope_profile(self, x1: float, y1: float, x2: float, y2: float,
                                   perp_sample_spacing_m: float = 0.10, body: bool = False):
        """
        slopes.compute_arc_slope_profile on the live grid of this loop (see
        update_local_grid_data). Returns (longitudinal slope, lateral, has_data);
        with body=True the edge is extended by half a body on each side.
        """
        if self._live_plane_field() is not None:
            gx, gy = self._plane_field
            return slopes.plane_slope_profile(gx, gy, self.grid_origin_x, self.grid_origin_y, self.cell_size,
                                              x1, y1, x2, y2,
                                              body_ext_m=(slopes.ARC_BODY_EXTENSION_M if body else 0.0))
        return slopes.compute_arc_slope_profile(
            self.current_terrain_2d, self.grid_origin_x, self.grid_origin_y, self.cell_size,
            x1, y1, x2, y2, perp_sample_spacing_m=perp_sample_spacing_m,
            valid_2d=self.current_valid_2d,
            body_ext_m=(slopes.ARC_BODY_EXTENSION_M if body else 0.0)
        )

    def _live_plane_field(self):
        """Plane gradient field of the live scan, once per scan."""
        if self._plane_field is None and self.current_terrain_2d is not None and self.cell_size:
            t = np.asarray(self.current_terrain_2d, dtype=np.float64)
            v = (np.ones(t.shape, dtype=bool) if self.current_valid_2d is None
                 else np.asarray(self.current_valid_2d, dtype=bool))
            gx, gy, _ = slopes.plane_gradient_field(np.where(v, t, np.nan), v, self.cell_size,
                                                    half_window_m=slopes.PLANE_EDGE_HALF_WINDOW_M)
            self._plane_field = (gx, gy)
        return self._plane_field

    def sample_terrain_between_points(self, x1: float, y1: float, x2: float, y2: float,
                                       node_idx1: Optional[int] = None, node_idx2: Optional[int] = None,
                                       precomputed_slope: Optional[Tuple[float, float, bool]] = None,
                                       need_roughness: bool = True):
        """
        Difficulty of the stretch (x1, y1) -> (x2, y2): (longitudinal slope, lateral slope,
        roughness). Used for the edge cost and the gait choice.

        Slope: directional, with the body (body_slope on compute_arc_slope_profile). Sources,
        from the best to the coarsest:
          1. the current scan (self.current_terrain_2d);
          2. the global height map, for a stretch already seen but now outside the window;
          3. none: an edge never seen costs its length only.
        precomputed_slope: profile already computed by the caller (3 or 6 values), so it is not redone.

        Roughness: 90th percentile of the per-cell field along the stretch (OCCUPANCY_SAMPLES_PER_M
        samples per metre); outside the scan, 0. need_roughness=False
        skips it (with gamma = 0 it does not enter the cost).

        node_idx1/node_idx2: node ids, for the global map cache.
        """
        dist = float(np.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2))
        num_samples = max(OCCUPANCY_SAMPLES_MIN, int(dist * OCCUPANCY_SAMPLES_PER_M))

        # --- Roughness: isotropic, from the per-cell field of the scan ---
        sampled_roughness = []
        has_rough_grid = (need_roughness and self.current_rough_2d is not None
                          and self.grid_origin_x is not None and self.cell_size is not None)
        if has_rough_grid:
            num_rows, num_cols = self.current_rough_2d.shape
            for i in range(num_samples):
                t = i / (num_samples - 1)
                cx = x1 + t * (x2 - x1)
                cy = y1 + t * (y2 - y1)

                dx = cx - self.grid_origin_x
                dy = cy - self.grid_origin_y
                col_idx = int(np.floor(dx / self.cell_size))   # floor: int() is wrong below zero
                row_idx = int(np.floor(dy / self.cell_size))

                if 0 <= row_idx < num_rows and 0 <= col_idx < num_cols:
                    sampled_roughness.append(self.current_rough_2d[row_idx, col_idx])

        actual_roughness = slopes.p90(sampled_roughness) if sampled_roughness else 0.0

        # --- Slope: directional and with the body (body_slope), from the live scan ---
        if precomputed_slope is None:
            precomputed_slope = self.compute_arc_slope_profile(x1, y1, x2, y2, body=True)
        longitudinal_slope, lateral_slope, has_slope_data = body_slope(precomputed_slope)
        source = 'live'

        if not has_slope_data and self.global_terrain_map is not None:
            # Outside the current scan: the global map, if the stretch had already been seen.
            g_long, g_lat, g_has_data = self._global_slope(x1, y1, x2, y2, node_idx1, node_idx2)
            if g_has_data:
                longitudinal_slope, lateral_slope, has_slope_data = g_long, g_lat, True
                source = 'global_map'

        if not has_slope_data:
            # No data from any source: the edge costs its length only.
            longitudinal_slope, lateral_slope = 0.0, 0.0
            source = 'fallback_nodes'

        # Statistics: only for the summary, they decide nothing.
        self.slope_source_counts[source] += 1
        self.last_slope_source = source

        return float(longitudinal_slope), float(lateral_slope), actual_roughness

    def _compute_edge_weight(self, idx1: int, idx2: int, dist: float,
                             precomputed_slope: Optional[Tuple[float, float, bool]] = None) -> float:
        """
        Edge cost: alpha * length + beta * longitudinal slope + beta_lateral * lateral slope
        + gamma * roughness, with the slopes from sample_terrain_between_points.
        The slope term is fixed per edge (not per metre): it favours long edges, which is
        intended (see CHANGELOG 2026-10-14). precomputed_slope avoids recomputing the profile.
        """
        x1, y1 = self.nodes[idx1]
        x2, y2 = self.nodes[idx2]

        # With gamma = 0 roughness does not enter the cost, so it is not sampled (the gait
        # asks sample_terrain_between_points for it directly).
        longitudinal_slope, lateral_slope, actual_roughness = self.sample_terrain_between_points(
            x1, y1, x2, y2, node_idx1=idx1, node_idx2=idx2,
            precomputed_slope=precomputed_slope, need_roughness=(self.gamma != 0.0)
        )

        # Edge cost
        weight = ((self.alpha * dist) + (self.beta * longitudinal_slope) +
                 (self.beta_lateral * lateral_slope) + (self.gamma * actual_roughness))
        return float(weight)

    def _global_slope(self, x1, y1, x2, y2, idx1=None, idx2=None):
        """
        Slope from the global map, with a per-edge cache. The cache is used only when the points
        really are the two nodes (not for a partial stretch towards an intermediate point).
        """
        tm = self.global_terrain_map

        def _with_body(x1, y1, x2, y2):
            # As for the live one (sample_terrain_between_points): the worse of edge and
            # edge extended by half a body, only if the edge has data of its own.
            ext = slopes.ARC_BODY_EXTENSION_M
            if ext <= 0:
                return tm.compute_arc_slope_profile(x1, y1, x2, y2)
            r = tm.compute_arc_slope_profile(x1, y1, x2, y2, body_ext_m=ext)
            return (r[3], r[4], True) if r[2] else r[:3]

        cacheable = (idx1 is not None and idx2 is not None and idx1 in self.nodes and idx2 in self.nodes
                     and self.nodes[idx1] == (x1, y1) and self.nodes[idx2] == (x2, y2))
        if not cacheable:
            return _with_body(x1, y1, x2, y2)
        key = (min(idx1, idx2), max(idx1, idx2))
        hit = self._gslope_cache.get(key)
        if hit is None:
            hit = _with_body(x1, y1, x2, y2)
            self._gslope_cache[key] = hit
        return hit

    def _sync_global_slope_cache(self):
        """
        Drop the cache entries on which the global map has changed: the edges whose
        rectangle (widened by the lateral slice) intersects an area updated after the
        computation. If the map does not record the updated areas, clear everything (always correct).
        """
        tm = self.global_terrain_map
        if tm is None:
            self._gslope_cache.clear()
            return
        if id(tm) != self._gslope_map_id:
            self._gslope_cache.clear()
            self._gslope_map_id = id(tm)
            self._gslope_seen_updates = len(getattr(tm, 'update_rects', None) or [])
            return
        rects = getattr(tm, 'update_rects', None)
        if rects is None:
            self._gslope_cache.clear()
            return
        new = rects[self._gslope_seen_updates:]
        self._gslope_seen_updates = len(rects)
        if not new or not self._gslope_cache:
            return
        self._sync_slope_index(tm, new)

    def _sync_slope_index(self, tm, new):
        """
        Drop the cached global slopes of the edges whose box touches the areas just updated,
        with an index of the cached edges (key, box) kept up to date as the keys enter the
        cache.
        """
        cache = self._gslope_cache
        if cache.cleared or getattr(self, '_gs_index_of', None) is not cache:
            self._gs_index_of = cache
            self._gs_keys, self._gs_box, self._gs_alive = [], np.empty((0, 4)), np.empty(0, dtype=bool)
            cache.cleared = False
        # The keys added since the last look go into the index; those whose nodes are no
        # longer in the graph leave the cache.
        if cache.new_keys:
            add = []
            for k in cache.new_keys:
                if k not in cache:
                    continue
                if k[0] in self.nodes and k[1] in self.nodes:
                    add.append(k)
                else:
                    dict.__delitem__(cache, k)
            cache.new_keys = []
            if add:
                a = np.array([self.nodes[k[0]] for k in add]); b = np.array([self.nodes[k[1]] for k in add])
                m = slopes.LATERAL_SLICE_HALF_WIDTH_M + 2 * tm.resolution + slopes.ARC_BODY_EXTENSION_M
                box = np.column_stack([np.minimum(a[:, 0], b[:, 0]) - m, np.maximum(a[:, 0], b[:, 0]) + m,
                                       np.minimum(a[:, 1], b[:, 1]) - m, np.maximum(a[:, 1], b[:, 1]) + m])
                self._gs_keys.extend(add)
                self._gs_box = np.vstack([self._gs_box, box])
                self._gs_alive = np.concatenate([self._gs_alive, np.ones(len(add), dtype=bool)])
        if not cache:
            return
        box, alive = self._gs_box, self._gs_alive
        stale = np.zeros(len(alive), dtype=bool)
        for (rxmin, rxmax, rymin, rymax) in new:
            stale |= (box[:, 1] >= rxmin) & (box[:, 0] <= rxmax) & (box[:, 3] >= rymin) & (box[:, 2] <= rymax)
        stale &= alive
        for j in np.nonzero(stale)[0]:
            dict.__delitem__(cache, self._gs_keys[j])
        alive &= ~stale
        # Compaction when most of the index is dead.
        if len(alive) > 1024 and alive.sum() < len(alive) // 2:
            keep = np.nonzero(alive)[0]
            self._gs_keys = [self._gs_keys[j] for j in keep]
            self._gs_box, self._gs_alive = box[keep], alive[keep]

    def _traversed_edge_ok(self, a, b, global_map) -> bool:
        """
        An edge travelled by the robot stays in the graph without checks (it is free by
        construction), except if it was blocked afterwards (confirmed block or physical failure)
        or if it now passes over the spot of a fall: an edge travelled on the way out and then
        blocked must not come back into the graph at the next rebuild.
        """
        key = (min(a, b), max(a, b))
        if key in self.tracker_blocked_edges:
            return False
        if global_map is not None and hasattr(global_map, 'segment_hits_hazard'):
            (xa, ya), (xb, yb) = self.nodes[a], self.nodes[b]
            if global_map.segment_hits_hazard(xa, ya, xb, yb, geometry.PRM_EDGE_SAFETY_MARGIN_M):
                return False
        return True

    def _occupancy_blocked(self, idx1, idx2, dist, global_map, edge_safety_margin,
                           use_live=True) -> bool:
        """
        True if the edge is blocked by occupancy: by the preliminary discard on the live scan
        (LIVE_PREFILTER_OD_M) or by the global map, with a sample every 10 cm. The samples
        within robot_node_ignore_m of the robot node do not count for the global map.
        """
        x1, y1 = self.nodes[idx1]
        x2, y2 = self.nodes[idx2]
        if use_live and self.live_obstacles is not None:
            if self._live_blocked_many([(idx1, idx2, float(dist))])[0]:
                return True
        ignore_xy = None
        if self.robot_node is not None and self.robot_node in (idx1, idx2) and self.robot_node_ignore_m > 0:
            ignore_xy = self.nodes[self.robot_node]
        # ceil + 1: step between samples <= 1/OCCUPANCY_SAMPLES_PER_M.
        num_samples = max(OCCUPANCY_SAMPLES_MIN, int(np.ceil(dist * OCCUPANCY_SAMPLES_PER_M)) + 1)
        for k in range(num_samples):
            t = k / (num_samples - 1)
            sx = x1 + t * (x2 - x1)
            sy = y1 + t * (y2 - y1)
            if ignore_xy is not None and np.hypot(sx - ignore_xy[0], sy - ignore_xy[1]) <= self.robot_node_ignore_m:
                continue
            if global_map.is_occupied(sx, sy, safety_margin=edge_safety_margin):
                return True
        return False

    def _occupancy_blocked_many(self, pairs, global_map, edge_safety_margin):
        """
        _occupancy_blocked for many edges together: [(idx1, idx2, dist), ...] -> bool array,
        Identical edge by edge (same samples, same exemption around the robot node, same
        GlobalGrid test through occupied_many).
        """
        # Preliminary discard on the live scan (LIVE_PREFILTER_OD_M) and global map:
        # the outcome is the or of the two.
        live = self._live_blocked_many(pairs)
        self.live_veto_last = int(live.sum())
        out = self._global_occupancy_blocked_many(pairs, global_map, edge_safety_margin)
        return out | live

    def _global_occupancy_blocked_many(self, pairs, global_map, edge_safety_margin):
        """The global map check of _occupancy_blocked_many, without the live scan."""
        n_pairs = len(pairs)
        out = np.zeros(n_pairs, dtype=bool)
        if n_pairs == 0 or global_map is None or edge_safety_margin <= 0.0:
            return out
        if not hasattr(global_map, 'occupied_many'):
            for i, (a, b, d) in enumerate(pairs):
                out[i] = self._occupancy_blocked(a, b, d, global_map, edge_safety_margin,
                                                 use_live=False)
            return out
        a_ids = [p[0] for p in pairs]
        b_ids = [p[1] for p in pairs]
        xy1 = np.array([self.nodes[a] for a in a_ids], dtype=np.float64)
        xy2 = np.array([self.nodes[b] for b in b_ids], dtype=np.float64)
        d = np.array([p[2] for p in pairs], dtype=np.float64)
        ns = np.maximum(OCCUPANCY_SAMPLES_MIN,
                        np.ceil(d * OCCUPANCY_SAMPLES_PER_M).astype(np.int64) + 1)
        ignore_xy = None
        touches = np.zeros(n_pairs, dtype=bool)
        if self.robot_node is not None and self.robot_node_ignore_m > 0 and self.robot_node in self.nodes:
            ignore_xy = self.nodes[self.robot_node]
            touches = np.array([(a == self.robot_node) or (b == self.robot_node)
                                for a, b in zip(a_ids, b_ids)], dtype=bool)
        for m in np.unique(ns):
            sel = np.nonzero(ns == m)[0]
            t = np.arange(int(m)) / (int(m) - 1)
            sx = xy1[sel, 0, None] + t[None, :] * (xy2[sel, 0] - xy1[sel, 0])[:, None]
            sy = xy1[sel, 1, None] + t[None, :] * (xy2[sel, 1] - xy1[sel, 1])[:, None]
            keep = None
            if ignore_xy is not None and touches[sel].any():
                near = np.hypot(sx - ignore_xy[0], sy - ignore_xy[1]) <= self.robot_node_ignore_m
                keep = ~(near & touches[sel, None])
            occ = global_map.occupied_many(sx, sy, safety_margin=edge_safety_margin)
            if keep is not None:
                occ &= keep
            if getattr(self, 'live_snap', None) is not None:
                # Where the scan of this cycle sees, it decides (with the frontier's rule, see
                # _frontier_blocked_xy); the global map only where it does not see.
                rows, cols, inside = safe_frontier._cells(self.live_snap, sx, sy)
                occ &= ~(inside & self.live_snap.seen[rows, cols])
            out[sel] = occ.any(axis=1)
        if getattr(self, 'live_snap', None) is not None:
            # The spots of a fall stay blocking also where the scan sees: there the terrain
            # looks normal to the sensors (see GlobalGrid.mark_hazard).
            out |= self._hazard_hits(xy1, xy2, global_map, edge_safety_margin)
        return out

    @staticmethod
    def _hazard_hits(xy1, xy2, global_map, margin):
        """For each segment: True if it passes within (radius + margin) of a hazard disk
        (GlobalGrid.segment_hits_hazard, on arrays)."""
        out = np.zeros(len(xy1), dtype=bool)
        for hx, hy, hr in getattr(global_map, 'hazards', None) or ():
            d = xy2 - xy1
            L2 = np.einsum('ij,ij->i', d, d)
            t = np.clip(np.where(L2 < 1e-12, 0.0, ((hx - xy1[:, 0]) * d[:, 0] + (hy - xy1[:, 1]) * d[:, 1])
                                 / np.maximum(L2, 1e-12)), 0.0, 1.0)
            out |= np.hypot(xy1[:, 0] + t * d[:, 0] - hx, xy1[:, 1] + t * d[:, 1] - hy) <= hr + margin
        return out

    def _prefill_global_slope_nodata(self, pairs):
        """
        Cache (0, 0, False) -- "no data" -- for the edges on which the global terrain map
        would certainly answer so (GlobalTerrainGrid.certainly_no_slope_data): it is the
        same value, in the same direction, that _global_slope would compute at the first call.
        """
        tm = self.global_terrain_map
        if tm is None or not hasattr(tm, 'certainly_no_slope_data') or not pairs:
            return 0
        todo = [(a, b) for a, b, _ in pairs
                if (min(a, b), max(a, b)) not in self._gslope_cache]
        if not todo:
            return 0
        xy1 = np.array([self.nodes[a] for a, _ in todo], dtype=np.float64)
        xy2 = np.array([self.nodes[b] for _, b in todo], dtype=np.float64)
        nodata = tm.certainly_no_slope_data(xy1[:, 0], xy1[:, 1], xy2[:, 0], xy2[:, 1])
        n = 0
        for (a, b), nd in zip(todo, nodata):
            if nd:
                self._gslope_cache[(min(a, b), max(a, b))] = (0.0, 0.0, False)
                n += 1
        return n

    def precompute_arc_slopes(self, pairs, skip=None):
        """
        Slope of many pairs in one go, with the matrices of
        slopes.arc_slope_profiles_batch: numbers identical to the edge-by-edge computation.

        pairs: [(idx1, idx2, dist)], in the direction they will be evaluated; skip: mask of
        the pairs not to compute (e.g. already discarded for occupancy).
        Returns, for every pair, the live profile (6 values, like
        compute_arc_slope_profile(..., body=True)) or None if skipped. Also fills the global
        slope cache (_gslope_cache) for the pairs without live data, with the same value and
        the same direction _global_slope would compute at the first call.
        """
        n = len(pairs)
        out = [None] * n
        if n == 0:
            return out
        use = np.ones(n, dtype=bool) if skip is None else ~np.asarray(skip, dtype=bool)
        idx = np.nonzero(use)[0]
        if idx.size == 0:
            return out
        xy1 = np.array([self.nodes[pairs[i][0]] for i in idx], dtype=np.float64)
        xy2 = np.array([self.nodes[pairs[i][1]] for i in idx], dtype=np.float64)
        ext = slopes.ARC_BODY_EXTENSION_M
        if self._live_plane_field() is not None:
            gx, gy = self._plane_field
            live = slopes.plane_slope_profiles_batch(gx, gy, self.grid_origin_x, self.grid_origin_y,
                                                     self.cell_size, xy1[:, 0], xy1[:, 1], xy2[:, 0], xy2[:, 1])
        else:
            live = slopes.compute_arc_slope_profiles_batch(
                self.current_terrain_2d, self.grid_origin_x, self.grid_origin_y, self.cell_size,
                xy1[:, 0], xy1[:, 1], xy2[:, 0], xy2[:, 1],
                valid_2d=self.current_valid_2d, body_ext_m=ext)
        for j, i in enumerate(idx):
            r = live[j]
            out[i] = (float(r[0]), float(r[1]), bool(r[2]), float(r[3]), float(r[4]), bool(r[5]))
        tm = self.global_terrain_map
        if tm is not None and hasattr(tm, 'compute_arc_slope_profiles_batch') and ext > 0:
            need = [j for j, i in enumerate(idx) if not live[j, 2]
                    and (min(pairs[i][0], pairs[i][1]), max(pairs[i][0], pairs[i][1])) not in self._gslope_cache]
            if need:
                need = np.array(need)
                g = tm.compute_arc_slope_profiles_batch(xy1[need, 0], xy1[need, 1], xy2[need, 0], xy2[need, 1],
                                                        body_ext_m=ext)
                for j, r in zip(need, g):
                    a, b = pairs[idx[j]][0], pairs[idx[j]][1]
                    # like _global_slope._with_body: with the body if the edge has data of its own
                    self._gslope_cache[(min(a, b), max(a, b))] = (
                        (float(r[3]), float(r[4]), True) if r[2] else (float(r[0]), float(r[1]), False))
        return out

    def _live_slope_certainly_nodata(self, pairs):
        """
        For every pair: True if compute_arc_slope_profile on the live scan would exit at once
        with "no data" (its own quick exit, same numbers).
        """
        n = len(pairs)
        out = np.ones(n, dtype=bool)
        if (n == 0 or self.current_terrain_2d is None or self.grid_origin_x is None
                or self.cell_size is None):
            return out
        xy1 = np.array([self.nodes[a] for a, _, _ in pairs], dtype=np.float64)
        xy2 = np.array([self.nodes[b] for _, b, _ in pairs], dtype=np.float64)
        num_rows, num_cols = self.current_terrain_2d.shape
        pad = slopes.LATERAL_SLICE_HALF_WIDTH_M + self.cell_size
        x_hi = self.grid_origin_x + num_cols * self.cell_size
        y_hi = self.grid_origin_y + num_rows * self.cell_size
        out = ((np.maximum(xy1[:, 0], xy2[:, 0]) + pad < self.grid_origin_x)
               | (np.minimum(xy1[:, 0], xy2[:, 0]) - pad > x_hi)
               | (np.maximum(xy1[:, 1], xy2[:, 1]) + pad < self.grid_origin_y)
               | (np.minimum(xy1[:, 1], xy2[:, 1]) - pad > y_hi))
        return out

    def _add_edge_without_data(self, idx1: int, idx2: int, dist: float) -> bool:
        """
        Area without data: edge on which no source has information (outside the scan, global
        terrain map certainly without data, occupancy free, not blocked, gamma = 0). Cost: its
        length only, as _evaluate_and_add_edge would give, same counters. Only for adjacencies
        just cleared (fresh).
        """
        self.slope_source_counts['fallback_nodes'] += 1
        self.last_slope_source = 'fallback_nodes'
        weight = float(self.alpha * dist)
        self.edges.setdefault(idx1, []).append((idx2, weight))
        self.edges.setdefault(idx2, []).append((idx1, weight))
        self.edge_validity[(min(idx1, idx2), max(idx1, idx2))] = True
        return True

    def _evaluate_and_add_edge(self, idx1: int, idx2: int, dist: float,
                               global_map=None, edge_safety_margin: float = 0.0,
                               force: bool = False, occ_blocked=None,
                               fresh: bool = False, live_prof=None) -> bool:
        """
        Decide whether edge idx1-idx2 is allowed and, if so, add it with its weight.
        Checks in order: edge blocked, occupancy, slope with the body; then the weight.

        force=True skips the vetoes and adds the edge anyway: only for the stretch the robot
        has just travelled on its own legs, free by construction.
        occ_blocked: outcome already computed by _occupancy_blocked_many (None = computed here).
        fresh=True: the adjacencies have just been cleared, there is no old edge to remove.
        live_prof: slope profile already computed in batch (precompute_arc_slopes).
        Returns True if the edge was added.
        """
        x1, y1 = self.nodes[idx1]
        x2, y2 = self.nodes[idx2]
        key = (min(idx1, idx2), max(idx1, idx2))

        long_slope, lat_slope, has_slope_data = 0.0, 0.0, False
        prof = (long_slope, lat_slope, has_slope_data)
        if not force:
            if key in self.tracker_blocked_edges:
                self.edge_validity[key] = False
                return False

            # Occupancy (live scan and global map).
            if global_map is not None and edge_safety_margin > 0.0:
                blocked_now = (bool(occ_blocked) if occ_blocked is not None else
                               self._occupancy_blocked(idx1, idx2, dist, global_map, edge_safety_margin))
                if blocked_now:
                    self._record_occupancy_veto(key)
                    self.edge_validity[key] = False
                    return False

            # Slope with the body, forward or sideways. live_prof = profile already computed in
            # batch (precompute_arc_slopes).
            prof = (live_prof if live_prof is not None
                    else self.compute_arc_slope_profile(x1, y1, x2, y2, body=True))
            long_slope, lat_slope, has_slope_data = body_slope(prof)
            if has_slope_data:
                self.edge_slope_info[key] = (long_slope, lat_slope)  # for visualization
                if self._record_slope_veto(key, long_slope, lat_slope):
                    self.edge_validity[key] = False
                    return False

        weight = self._compute_edge_weight(
            idx1, idx2, dist,
            precomputed_slope=(None if force else prof))

        if fresh:
            self.edges.setdefault(idx1, []).append((idx2, weight))
            self.edges.setdefault(idx2, []).append((idx1, weight))
        else:
            self.edges[idx1] = [(n, w) for n, w in self.edges.get(idx1, []) if n != idx2]
            self.edges[idx2] = [(n, w) for n, w in self.edges.get(idx2, []) if n != idx1]
            self.edges[idx1].append((idx2, weight))
            self.edges[idx2].append((idx1, weight))
        self.edge_validity[key] = True
        return True
