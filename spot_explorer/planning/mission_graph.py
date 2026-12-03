"""
mission_graph.py -- the mission graph, built from the mission area (mission/area.py): the fixed
nodes on the points of the area (every 2 m, the serpentine goals, the robot at power-on on one
of them), then random nodes over the area (graph_nodes.py), the pairs between the minimum and
the maximum edge length.

The graph during the mission (PRM construction, edge update): mission/mission_prm.py.
Comparing graphs from the command line: tools/bench_graph.py.

How to use it
      mg = mission_graph.build_mission_graph(env)       # env: the MissionArea, set_origin done
      mg.into_prm(prm)                                  # the nodes, ids 0..N-1
      ...
      mg.add_edges_to_prm(prm, global_map, geometry.PRM_EDGE_SAFETY_MARGIN_M)
  add_edges_to_prm evaluates every pair with PRM._evaluate_and_add_edge, the same function
  used for all edges: vetoes and weights come from there. On the robot only the vetoes and
  weights are computed, which by construction cannot be precomputed: occupancy comes from
  the global map that fills up along the way, the edge slope from the terrain seen at that
  moment.

Same area, same parameters, same seed: the same graph, bit for bit. With sides multiple of 2 m
it is also the graph of the missions before 03-12-2026, when the fixed nodes were the centres
of the 2 m mission cells (inserted in the same order: rows to the left, then columns ahead).
"""

import math

import numpy as np

from spot_explorer import config as P          # node density, distribution, edges
from spot_explorer.perception import geometry
from spot_explorer.planning import edge_evaluation
from spot_explorer.planning.graph_nodes import (RANDOM_DISTRIBUTIONS, connected_components, draw_seed,
                                                measured_covering, radius_pairs, random_points)
from spot_explorer import missionLog as ML


def _special_pairs(prm):
    """Edges travelled by the robot and edges blocked in the attempt, as (min, max) pairs."""
    out = {(min(a, b), max(a, b)) for a, b in getattr(prm, 'traversed_edges', ())}
    out |= {(min(a, b), max(a, b)) for a, b in getattr(prm, 'tracker_blocked_edges', ())}
    return out


# ========================================================================================
# The mission graph
# ========================================================================================

class MissionGraph:
    """
    The ready graph: nodes, geometric adjacency with the lengths, and the hooks to load it
    into the PRM. It contains no weights or vetoes: those depend on the terrain and the PRM
    computes them on the local data (see add_edges_to_prm).
    """

    def __init__(self, extent, origin_xy, origin_yaw, xy_local, pairs, lengths, n_fixed,
                 origin_node_id, min_edge_m, reach_m, n_short_pairs, distribution,
                 density_per_m2, seed, covering, sampling_note=""):
        self.extent = tuple(float(v) for v in extent)   # (x0, x1, y0, y1) in the area frame
        self.origin_xy = (float(origin_xy[0]), float(origin_xy[1]))
        self.origin_yaw = float(origin_yaw)
        self.min_edge_m, self.reach_m = float(min_edge_m), float(reach_m)

        self.xy_local = xy_local        # (N, 2) area frame
        self.pairs = pairs              # (E, 2) node indices, sorted
        self.lengths = lengths          # (E,)   metres
        self.n_fixed = int(n_fixed)     # nodes 0..n_fixed-1: the points of the area
        self.origin_node_id = origin_node_id      # node under the robot at start-up
        self.n_short_pairs = int(n_short_pairs)
        self.distribution = distribution
        self.density_per_m2 = float(density_per_m2)
        self.seed = int(seed)
        self.covering = covering                  # (maximum, 95th percentile), measured
        self.sampling_note = sampling_note

        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        self.xy = np.column_stack((
            self.origin_xy[0] + xy_local[:, 0] * c - xy_local[:, 1] * s,
            self.origin_xy[1] + xy_local[:, 0] * s + xy_local[:, 1] * c,
        ))

        deg = np.zeros(len(xy_local), dtype=np.int64)
        for a, b in self.pairs:
            deg[a] += 1
            deg[b] += 1
        self.degrees = deg
        (self.n_components, self.biggest_component,
         self.n_isolated) = connected_components(len(xy_local), self.pairs)

    # -- properties --------------------------------------------------------------------
    @property
    def n_nodes(self):
        return int(len(self.xy))

    @property
    def n_edges(self):
        return int(len(self.pairs))

    @property
    def area_m2(self):
        x0, x1, y0, y1 = self.extent
        return (x1 - x0) * (y1 - y0)

    @property
    def is_connected(self):
        return self.n_components == 1

    @property
    def covering_m(self):
        return float(self.covering[0])

    def describe(self):
        """The graph in a dict, for mission_summary.json and to replay the mission."""
        return dict(nodes=self.n_nodes, pairs=self.n_edges, fixed_nodes=self.n_fixed,
                    edge_min_m=self.min_edge_m, edge_max_m=round(self.reach_m, 6),
                    coverage_m=round(self.covering_m, 4), distribution=self.distribution,
                    node_density_m2=self.density_per_m2, seed=self.seed)

    def node_ids(self):
        """The node ids, 0..N-1: the same PRM.nodes will use."""
        return np.arange(self.n_nodes, dtype=np.int64)

    # -- hooking into the PRM ---------------------------------------------------------------
    def into_prm(self, prm):
        """
        Put the NODES into the PRM (prm.add_node), with ids 0..N-1. No edges: the edges
        come from add_edges_to_prm, which needs the terrain data.
        """
        for k in range(self.n_nodes):
            prm.add_node(int(k), float(self.xy[k, 0]), float(self.xy[k, 1]))
        return self.n_nodes

    def add_edges_to_prm(self, prm, global_map=None, edge_safety_margin=0.0, verbose=True,
                         incremental=False):
        """
        Evaluate the pairs already computed and add the allowed ones with
        PRM._evaluate_and_add_edge: vetoes (blocked edges, occupancy in the global map,
        longitudinal and lateral slope) and weights. The pairs are those computed when the graph
        was built, no geometric pairing is redone.

        incremental: re-evaluate only the pairs near the areas with new data since the last
        evaluation (prm.dirty_rects, see edge_evaluation.DIRTY_MARGIN_M); the others keep the edge
        and weight they have. The result is the same as the full build: outside those areas
        no data entering the evaluation has changed. It falls back to the full build when it
        cannot be known what changed (see _dirty_pairs).
        """
        todo_all = [(int(a), int(b), float(d)) for (a, b), d in zip(self.pairs, self.lengths)
                    if int(a) in prm.nodes and int(b) in prm.nodes]
        dirty = self._dirty_pairs(prm, global_map, todo_all) if incremental else None
        prm.robot_node = None          # the exemption near the robot applies only to the current node
        todo = self._clear_pairs(prm, todo_all, dirty)
        prm._sync_global_slope_cache()
        added, n_fast = self._evaluate_pairs(prm, todo, global_map, edge_safety_margin)
        self.last_update = (len(todo), len(todo_all), dirty is not None)
        self._restore_traversed_edges(prm, global_map)

        # The areas just re-evaluated are settled. The current live window stays
        # "to redo": its edges were judged on the live data, and next time,
        # with the robot elsewhere, the full build would judge them on the global map.
        prm.dirty_rects = list(prm.live_rects())
        prm.hazards_seen = len(getattr(global_map, 'hazards', ()) or ())
        prm.special_seen = _special_pairs(prm)
        prm.built = True
        prm.flush_slope_log("build")
        if verbose and dirty is not None:
            ML.mission_graph_graph_local_update_re_evaluated(added, todo, todo_all)
        elif verbose:
            ML.mission_graph_graph_edges_allowed_out_pairs(added, n_fast, self)
        return added

    @staticmethod
    def _clear_pairs(prm, todo_all, dirty):
        """
        Remove from the PRM the edges about to be evaluated and return their pairs: all of
        them (dirty None, full build) or those of the dirty mask. They are then evaluated as in
        a build from scratch (adjacencies just cleared: fresh applies here too).
        """
        if dirty is None:
            for idx in prm.nodes:
                prm.edges[idx] = []
            prm.edge_validity = {}
            return todo_all
        todo = [p for p, m in zip(todo_all, dirty) if m]
        drop = {}
        for a, b, _d in todo:
            drop.setdefault(a, set()).add(b)
            drop.setdefault(b, set()).add(a)
            prm.edge_validity.pop((a, b) if a < b else (b, a), None)
        for n, others in drop.items():
            prm.edges[n] = [(m, w) for m, w in prm.edges.get(n, []) if m not in others]
        return todo

    def _evaluate_pairs(self, prm, todo, global_map, edge_safety_margin):
        """
        Evaluate the pairs with PRM._evaluate_and_add_edge, with the batch computations done
        first. Returns (edges added, of which in an area without data).
        """
        # Occupancy of all pairs in one go and global slope cache
        # filled where there is certainly no data (identical outcomes, see
        # PRM._occupancy_blocked_many and PRM._prefill_global_slope_nodata). The adjacencies have
        # just been cleared and the pairs are distinct: fresh=True.
        use_occ = global_map is not None and edge_safety_margin > 0.0
        occ_flags = (prm._occupancy_blocked_many(todo, global_map, edge_safety_margin)
                     if use_occ else [None] * len(todo))
        prm._prefill_global_slope_nodata(todo)
        fresh = self._pairs_distinct()
        # Area without data: edges on which no source has information get
        # the fallback cost directly, identical to that of the full path (see
        # PRM._add_edge_without_data). Needs gamma = 0: with roughness in the cost, no.
        fast_ok = fresh and prm.gamma == 0.0
        live_nd = prm._live_slope_certainly_nodata(todo) if fast_ok else None
        tm = prm.global_terrain_map
        cache = prm._gslope_cache
        # Slopes of all the pairs to evaluate in one go (matrices), live and,
        # where there is no live data, from the global map. Same numbers as the edge-by-edge
        # computation, about 13 times faster (see PRM.precompute_arc_slopes).
        live_profs = prm.precompute_arc_slopes(todo, skip=np.array([bool(o) for o in occ_flags], dtype=bool))
        added, n_fast = 0, 0
        for i, ((a, b, d), occ) in enumerate(zip(todo, occ_flags)):
            if fast_ok and live_nd[i] and not occ:
                key = (a, b) if a < b else (b, a)
                g = cache.get(key) if tm is not None else (0.0, 0.0, False)
                if key not in prm.tracker_blocked_edges and g is not None and g[2] is False:
                    prm._add_edge_without_data(a, b, d)
                    added += 1
                    n_fast += 1
                    continue
            if prm._evaluate_and_add_edge(a, b, d, global_map, edge_safety_margin,
                                          occ_blocked=occ, fresh=fresh, live_prof=live_profs[i]):
                added += 1
        return added, n_fast

    @staticmethod
    def _restore_traversed_edges(prm, global_map):
        """The edges travelled by the robot are free by construction and are put back anyway
        (the stop nodes are often below min_edge_length), unless blocked afterwards."""
        for a, b in list(prm.traversed_edges):
            if a in prm.nodes and b in prm.nodes:
                if not prm._traversed_edge_ok(a, b, global_map):
                    prm.traversed_edges.discard((a, b))
                    continue
                (xa, ya), (xb, yb) = prm.nodes[a], prm.nodes[b]
                prm._evaluate_and_add_edge(a, b, float(math.hypot(xb - xa, yb - ya)), force=True)

    def _dirty_pairs(self, prm, global_map, todo):
        """
        Mask of the pairs to re-evaluate (edge rectangle, widened by
        edge_evaluation.DIRTY_MARGIN_M, touching an area of prm.dirty_rects), or None when the full
        build is needed: graph never built, terrain map reloaded from file (updated areas
        unknown), a new fall (mark_hazard does not go through a scan).

        The edges travelled by the robot and those blocked in the attempt are always
        re-evaluated, together with those that were so at the previous update: their outcome
        depends on those sets, not on the new data. They are few.
        """
        if not getattr(prm, 'built', False) or not hasattr(prm, 'dirty_rects'):
            return None
        tm = getattr(prm, 'global_terrain_map', None)
        if tm is not None and getattr(tm, 'update_rects', None) is None:
            return None
        if len(getattr(global_map, 'hazards', ()) or ()) != getattr(prm, 'hazards_seen', 0):
            return None
        mask = np.zeros(len(todo), dtype=bool)
        if not todo:
            return mask
        ia = np.array([p[0] for p in todo]); ib = np.array([p[1] for p in todo])
        a = np.array([prm.nodes[i] for i in ia]); b = np.array([prm.nodes[i] for i in ib])
        m = edge_evaluation.DIRTY_MARGIN_M
        xmin, xmax = np.minimum(a[:, 0], b[:, 0]) - m, np.maximum(a[:, 0], b[:, 0]) + m
        ymin, ymax = np.minimum(a[:, 1], b[:, 1]) - m, np.maximum(a[:, 1], b[:, 1]) + m
        for (rx0, rx1, ry0, ry1) in prm.dirty_rects:
            mask |= (xmax >= rx0) & (xmin <= rx1) & (ymax >= ry0) & (ymin <= ry1)
        special = _special_pairs(prm) | getattr(prm, 'special_seen', set())
        if special:
            mask |= np.array([(min(a, b), max(a, b)) in special for a, b in zip(ia.tolist(), ib.tolist())])
        return mask

    def _pairs_distinct(self):
        """True if no pair appears twice (in either direction). Computed once."""
        cached = getattr(self, '_distinct_cache', None)
        if cached is None:
            p = np.sort(np.asarray(self.pairs, dtype=np.int64).reshape(-1, 2), axis=1)
            cached = bool(p.shape[0] == 0 or np.unique(p, axis=0).shape[0] == p.shape[0])
            self._distinct_cache = cached
        return cached


    # -- diagnostics -------------------------------------------------------------------------
    def report(self):
        """The summary to print in the log, next to the [CONFIG] lines."""
        lo = float(self.lengths.min()) if self.n_edges else float('nan')
        hi = float(self.lengths.max()) if self.n_edges else float('nan')
        x0, x1, y0, y1 = self.extent
        out = [
            f"[GRAPH] Mission area {x1 - x0:g} x {y1 - y0:g} m = {self.area_m2:.0f} m2; random nodes, "
            f"edges between {self.min_edge_m:.2f} and {self.reach_m:.2f} m",
            # test_replay reads distribution, density and seed from this line.
            f"[GRAPH] Random nodes: distribution {self.distribution}, density "
            f"{self.density_per_m2:.2f} nodes/m2, seed {self.seed} "
            f"(to repeat: --distribution {self.distribution} "
            f"--density {self.density_per_m2:g} --seed {self.seed})",
        ]
        if self.sampling_note:
            out.append(f"[GRAPH] CAREFUL: {self.sampling_note}")
        out += [
            f"[GRAPH] {self.n_nodes} nodes ({self.n_fixed} fixed on the points of the area), "
            f"{self.n_nodes / self.area_m2:.2f} nodes/m2, "
            f"{self.n_edges} edges, mean degree {self.degrees.mean():.1f} "
            f"(min {int(self.degrees.min()) if self.n_nodes else 0}, "
            f"max {int(self.degrees.max()) if self.n_nodes else 0})",
            f"[GRAPH] Edge lengths {lo:.2f}-{hi:.2f} m, min_edge_length={self.min_edge_m:.2f} m, "
            f"{self.n_short_pairs} pairs of neighbours too close, not linked",
            f"[GRAPH] Measured coverage {self.covering[0]:.2f} m (95% of the area within "
            f"{self.covering[1]:.2f} m; a corridor usable by the frontier is at least "
            f"{2 * geometry.FRONTIER_CLEARANCE_M:.2f} m wide)",
            f"[GRAPH] Geometric connectivity: "
            + ("SINGLE component, no isolated node"
               if self.is_connected and self.n_isolated == 0 else
               f"{self.n_components} components, the largest with {self.biggest_component} "
               f"nodes out of {self.n_nodes}, {self.n_isolated} isolated"),
        ]
        if self.origin_node_id is not None:
            out.append(f"[GRAPH] Power-on = node {self.origin_node_id} (no boot node to add)")
        if not self.is_connected or self.n_isolated:
            out.append(f"[GRAPH] CAREFUL: the random graph is not connected with these "
                       f"parameters (density {self.density_per_m2:g} nodes/m2, edges "
                       f"{self.min_edge_m:.2f}-{self.reach_m:.2f} m): increase the density "
                       f"or the maximum edge length.")
        return "\n".join(out)

    def preview_png(self, path, zoom=None):
        """
        Draw the graph and its edges into a PNG, to look at it before going out.
        zoom: (x_min, x_max, y_min, y_max) in the area frame, for the details.
        """
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(9.5, 9.5))
        self.draw(ax, zoom=zoom)
        fig.tight_layout()
        fig.savefig(path, dpi=130)
        plt.close(fig)
        return path

    def draw(self, ax, zoom=None, legend=True, title_size=None,
             edge_color='0.78', edge_width=0.45, highlight=None):
        """
        Draw nodes, edges, the fixed nodes and the area border on a matplotlib axes (area frame).
        highlight: id of a node whose edges to highlight (its neighbours).
        """
        import matplotlib.pyplot as plt
        from matplotlib.collections import LineCollection

        segs = [[(self.xy_local[a, 0], self.xy_local[a, 1]),
                 (self.xy_local[b, 0], self.xy_local[b, 1])] for a, b in self.pairs]
        ax.add_collection(LineCollection(segs, colors=edge_color, linewidths=edge_width, zorder=1))
        if highlight is not None:
            mine = [s for s, (a, b) in zip(segs, self.pairs) if highlight in (a, b)]
            ax.add_collection(LineCollection(mine, colors='tab:blue', linewidths=0.8, alpha=0.7,
                                             zorder=2, label=f"edges of node {highlight}"))
        ax.plot(self.xy_local[:, 0], self.xy_local[:, 1], 'k.', ms=2.6, zorder=3)
        if self.n_fixed:
            ax.plot(self.xy_local[:self.n_fixed, 0], self.xy_local[:self.n_fixed, 1], 'o', ms=7, mfc='none',
                    mec='tab:orange', mew=1.4, zorder=4, label='point of the area (fixed node)')
        if self.origin_node_id is not None:
            ax.plot(self.xy_local[self.origin_node_id, 0], self.xy_local[self.origin_node_id, 1],
                    'bo', ms=9, zorder=5, label='power-on')
        x0, x1, y0, y1 = self.extent
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec='tab:green',
                                   ls='--', lw=1.0, alpha=0.65, zorder=2))
        if zoom:
            ax.set_xlim(zoom[0], zoom[1])
            ax.set_ylim(zoom[2], zoom[3])
        else:
            ax.autoscale_view()
        ax.set_aspect('equal', 'box')
        ax.set_xlabel('area x [m] -- ahead of the robot at power-on')
        ax.set_ylabel('area y [m] -- to the left of the robot')
        ax.set_title(f"random {self.distribution}, {self.density_per_m2:.3g} nodes/m2, seed {self.seed}\n"
                     f"{self.n_nodes} nodes, {self.n_edges} edges, "
                     f"coverage {self.covering_m:.2f} m", fontsize=title_size)
        if legend:
            ax.legend(loc='upper right', fontsize=8)


# ========================================================================================
# The function to call
# ========================================================================================

def build_mission_graph(env, min_edge_length=P.PRM_MIN_EDGE_M,
                        max_edge_length=P.PRM_MAX_EDGE_M,
                        connection_radius=P.PRM_CONNECTION_RADIUS_M,
                        border_margin_m=0.0, verbose=True,
                        distribution=None, density_per_m2=None, seed=None,
                        poisson_min_dist_m=None):
    """
    Build the mission graph on the area env (mission/area.MissionArea, set_origin done): the
    nodes come in its frame and are put in the world with its pose.

    Args:
        min_edge_length, max_edge_length, connection_radius: the same parameters as the PRM
            that will consume the graph -- they must match those passed to PRM().
        border_margin_m: margin to leave inside the mission border.
        distribution, density_per_m2, seed, poisson_min_dist_m: the random nodes (see
            graph_nodes.py); None = P.MISSION_RANDOM_*, P.MISSION_POISSON_MIN_DIST_M.
    """
    distribution = P.MISSION_RANDOM_DISTRIBUTION if distribution is None else distribution
    density_per_m2 = P.MISSION_RANDOM_DENSITY if density_per_m2 is None else density_per_m2
    seed = P.MISSION_RANDOM_SEED if seed is None else seed
    poisson_min_dist_m = P.MISSION_POISSON_MIN_DIST_M if poisson_min_dist_m is None else poisson_min_dist_m
    min_edge_m = float(min_edge_length)
    reach_m = min(float(connection_radius), float(max_edge_length))
    if distribution not in RANDOM_DISTRIBUTIONS:
        raise ValueError(f"unknown distribution {distribution!r}: one of {RANDOM_DISTRIBUTIONS}")
    if density_per_m2 is None or float(density_per_m2) <= 0:
        raise ValueError("the node density must be positive")
    if reach_m < min_edge_m:
        raise ValueError(f"maximum edge length {reach_m:.2f} m below the minimum "
                         f"{min_edge_m:.2f} m: no edge would be allowed")
    seed = draw_seed() if seed is None else int(seed)
    rng = np.random.default_rng(seed)

    x_min, x_max, y_min, y_max = env.extent
    box = (x_min + border_margin_m, x_max - border_margin_m,
           y_min + border_margin_m, y_max - border_margin_m)
    if box[1] <= box[0] or box[3] <= box[2]:
        raise ValueError("border margin too wide: no area for the nodes")

    # The points of the area: fixed nodes, the serpentine goals, the robot at power-on on one of
    # them (the origin). Rows to the left, then columns ahead: the order of the old cell centres.
    xs, ys = env.point_axes()
    fixed = np.array([(x, y) for y in ys for x in xs
                      if box[0] <= x <= box[1] and box[2] <= y <= box[3]], dtype=np.float64).reshape(-1, 2)
    rand_xy, note = random_points(distribution, density_per_m2, box, fixed, rng, poisson_min_dist_m)
    xy_local = np.vstack((fixed, rand_xy))
    d0 = np.hypot(xy_local[:, 0], xy_local[:, 1])
    origin_node_id = int(np.argmin(d0)) if len(d0) and d0.min() < 1e-9 else None

    pairs, lengths, n_short = radius_pairs(xy_local, min_edge_m, reach_m)
    mg = MissionGraph(env.extent, (env.origin_x, env.origin_y), env.origin_yaw, xy_local, pairs,
                      lengths, len(fixed), origin_node_id, min_edge_m, reach_m, n_short,
                      distribution, float(density_per_m2), seed, measured_covering(xy_local, box),
                      sampling_note=note)
    if verbose:
        ML.mission_graph_graph_line(mg)
    return mg
