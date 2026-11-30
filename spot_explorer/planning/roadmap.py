"""
Mission PRM (Probabilistic Road Map): lattice nodes (mission_graph), valid edges with
their cost, path search (Dijkstra).

An edge is valid if it does not pass near obstacles (live scan and global map) and is not
too steep; the cost is 1.0 * length + 2.0 * longitudinal slope + 2.0 * lateral slope
(+ 0 * roughness). Edges are re-evaluated at cell start (mission_graph,
add_edges_to_prm) and during the move around the robot (refresh_local_edge_weights).

Here: the graph, the cost layer (penalties), attaching the robot to a node, the path search.
The evaluation of the edges is in edge_evaluation.py, the veto statistics in edge_stats.py.
"""

import numpy as np
from typing import List, Tuple, Optional
import heapq
from spot_explorer import config as P
from spot_explorer.perception import geometry, slopes
from spot_explorer.planning import safe_frontier
from spot_explorer.planning.edge_evaluation import (OCCUPANCY_SAMPLES_MIN, OCCUPANCY_SAMPLES_PER_M,
                                                    EdgeEvaluation)
from spot_explorer.planning.edge_stats import EdgeStats


# --- Attaching the robot position to the graph ---------------------------------------------
# The graph does not grow during the mission: add_stop_node attaches the position to the
# suitable existing node (see anchor_node).
#   ANCHOR_SEARCH_M: radius in which to look for the node (leaves room to discard those behind
#     an obstacle).
#   ANCHOR_ON_NODE_M: within this distance the robot is "on" the node: only then does a block or
#     a failure on the edge leaving it really concern that graph edge.
#   ANCHOR_IGNORE_NEAR_M: around the robot position the global map does not count for
#     attaching (the robot is there); half width plus margin.
ANCHOR_SEARCH_M = 1.0
ANCHOR_ON_NODE_M = 0.15
ANCHOR_IGNORE_NEAR_M = 0.30
# Obstacle cost of a node (update_obstacle_costs), the costmap inflation idea: the edges check
# only that the body walks STRAIGHT along them (corridor + margin); turning on the spot at a node
# needs the body's circle (geometry.ROTATION_CLEARANCE_M, ~0.60 m). A node whose nearest obstacle
# is closer than OBSTACLE_COST_D0_M costs Dijkstra OBSTACLE_COST_W_M * ((D0 - d) / D0)^2 more,
# never infinite: where there is a roomier way the path takes it, where there is none (a
# corridor) it still passes.
OBSTACLE_COST_D0_M = 0.60
OBSTACLE_COST_W_M = 4.0

# Around the node the robot is in now, the global obstacle map is not used
# for the first STOP_NODE_MAP_IGNORE_M of every edge: there the safe frontier judges on the live
# data. Needed for example by a robot that got up after a fall, which is inside the hazard
# disk (0.50 m) marked around the spot: without it, every outgoing edge would be discarded.
# Applies only to the current node (set_robot_node).
STOP_NODE_MAP_IGNORE_M = 0.70


# Route of the visit in the path search (set_route_line, used by the frontier goals): every node
# entered costs ROUTE_WEIGHT x its distance from the route, up to ROUTE_SATURATION_M.
ROUTE_WEIGHT = 1.0
ROUTE_SATURATION_M = 1.0

# Exits of a node closed because the robot cannot turn there towards them (PRM.block_turns) open
# again once the robot is farther than this from the node (or than it was when they were closed,
# plus CruisePlanner's margin, if that is more).
TURN_BLOCK_KEEP_M = 1.0


class PRM(EdgeEvaluation, EdgeStats):
    """
    Mission graph: lattice nodes, valid edges with their cost, Dijkstra.
    """
    turn_blocked = {}   # never written: a PRM loaded from disk (pickle) without it reads none closed

    def __init__(self, max_edge_length: float = 2.0, connection_radius: float = 3.0,
                 min_edge_length: float = 0.5, alpha: float = 1.0, beta: float = 2.0, gamma: float = 0.0,
                 beta_lateral: float = None):
        """
        Args:
            max_edge_length, min_edge_length: maximum and minimum edge length (m)
            connection_radius: radius within which to look for neighbours (m)
            alpha: weight of the length in the cost
            beta: weight of the LONGITUDINAL slope (pitch)
            gamma: weight of the roughness (0: today roughness does not enter the cost)
            beta_lateral: weight of the LATERAL slope (roll); None = beta *
                slopes.LATERAL_SLOPE_COST_MULTIPLIER
        """
        self.max_edge_length = max_edge_length
        self.connection_radius = connection_radius
        self.min_edge_length = min_edge_length

        # Cost function parameters
        self.alpha = alpha  # Distance weight
        self.beta = beta  # Longitudinal slope weight (pitch)
        self.gamma = gamma  # Roughness weight
        self.beta_lateral = (beta_lateral if beta_lateral is not None
                             else beta * slopes.LATERAL_SLOPE_COST_MULTIPLIER)  # Lateral slope weight (roll)

        # Graph
        self.nodes = {}  # {point_idx: (x, y)}
        self.node_gradients = {}  # {point_idx: mean slope}, used only as a last resort
        self.node_roughness = {}  # {point_idx: mean roughness}, same
        self.edges = {}  # {point_idx: [(neighbor_idx, weight), ...]}
        self.edge_validity = {}  # {(idx1, idx2): bool} - caches edge validity
        self.built = False

        # Edges blocked by a confirmed block or a physical failure: excluded forever
        # (see mark_edge_invalid).
        self.tracker_blocked_edges = set()
        # Edges actually travelled by the robot (free by construction).
        self.traversed_edges = set()
        # Node the robot is in now, and radius within which the global map is not used
        # for the edges leaving it (see STOP_NODE_MAP_IGNORE_M).
        self.robot_node = None
        self.robot_node_ignore_m = 0.0
        # Set when an edge is discarded during the loop: the next turn refreshes the edges
        # (see mark_edge_blocked_soft and CellAttempt._scan_and_graph).
        self.needs_refresh = False

        # Path search: nodes it may pass through (None = all; used to keep planning inside
        # the cells already visited, see set_allowed_nodes).
        self.allowed_nodes = None

        # Cost layer: what is learned during the mission does not remove edges from the graph,
        # it adds a cost (possibly infinite) that Dijkstra adds to the edge weight. Today it is used
        # for the edges of a trap, forbidden for the current attempt only (_ATTEMPT_MARK).
        self.edge_penalty_persistent = {}   # (min,max) -> additional weight (possibly inf)
        self.edge_penalty_transient = {}
        self.node_penalty_persistent = {}   # idx -> additional weight (possibly inf)
        self.node_penalty_transient = {}
        self.node_obstacle_cost = {}        # idx -> cost of the nearest obstacle (update_obstacle_costs)
        # Exits of a node closed for a turn (block_turns): (node, neighbour) -> (x, y) of the node and
        # the distance within which it stays closed; DIRECTED (leaving the node towards the
        # neighbour), infinite cost while the robot is near the node.
        self.turn_blocked = {}

        self._init_edge_evaluation()   # live data, global height map, caches (edge_evaluation.py)
        self._init_stats()             # veto statistics (edge_stats.py)

    def clear_penalties_for_attempt(self):
        """
        End of a cell attempt: the traps applied to that attempt, not to the mission.
        Only those recorded as such are removed.
        """
        for k in [k for k, v in self.edge_penalty_persistent.items() if v == self._ATTEMPT_MARK]:
            del self.edge_penalty_persistent[k]
        for k in [k for k, v in self.node_penalty_persistent.items() if v == self._ATTEMPT_MARK]:
            del self.node_penalty_persistent[k]

    # Value used to mark "impassable, but only for this cell attempt".
    # It is a distinguishable infinity: it behaves as inf in the cost, and clear_penalties_for_attempt
    # recognizes exactly these entries.
    _ATTEMPT_MARK = float('inf')

    # ---- cost layer: reading ---------------------------------------------------------
    def node_penalty(self, idx: int) -> float:
        return (self.node_penalty_persistent.get(idx, 0.0)
                + self.node_penalty_transient.get(idx, 0.0)
                + self.node_obstacle_cost.get(idx, 0.0))

    def edge_penalty(self, idx1: int, idx2: int) -> float:
        key = (min(idx1, idx2), max(idx1, idx2))
        return (self.edge_penalty_persistent.get(key, 0.0)
                + self.edge_penalty_transient.get(key, 0.0))

    def effective_weight(self, idx1: int, idx2: int, weight: float, route: bool = False) -> float:
        """Geometric cost + edge penalty + arrival node penalty (+ _route_cost of the arrival
        node, for the path search: route=True). Infinite for an exit closed for a turn
        (block_turns)."""
        if self.turn_blocked and (idx1, idx2) in self.turn_blocked:
            return float('inf')
        w = weight + self.edge_penalty(idx1, idx2) + self.node_penalty(idx2)
        if route:
            w += self._route_cost(idx2)
        return w

    def block_turns(self, node, neighbours, keep_m=None):
        """Close the exits node -> neighbour (directed) for the path search: the robot arriving at
        node cannot turn on the spot towards them, forward nor backward (CruisePlanner._close_turns).
        They stay closed while the robot is within keep_m of the node (default TURN_BLOCK_KEEP_M;
        prune_turn_blocks): arriving from elsewhere, other turns are needed."""
        at = self.nodes.get(node)
        if at is not None:
            keep = TURN_BLOCK_KEEP_M if keep_m is None else max(float(keep_m), TURN_BLOCK_KEEP_M)
            blocked = self.__dict__.setdefault('turn_blocked', {})
            for v in neighbours:
                blocked[(node, v)] = (float(at[0]), float(at[1]), keep)

    def prune_turn_blocks(self, x, y):
        """The exits closed for a turn at a node the robot (x, y) has left open again."""
        blocked = self.__dict__.get('turn_blocked', {})
        for key, (nx, ny, keep) in list(blocked.items()):
            if np.hypot(nx - x, ny - y) > keep:
                del blocked[key]

    def set_route_line(self, points):
        """The route of the visit (list of (x, y), e.g. the cell centres in visiting order) for
        the path search: every node entered costs ROUTE_WEIGHT x its distance from the line,
        saturated at ROUTE_SATURATION_M so that going round a big obstacle stays possible. Set
        by the frontier goals (mission/frontier.py) to keep an orderly sweep; None = no line."""
        pts = None if points is None else np.asarray([p for p in points if p is not None],
                                                     dtype=np.float64).reshape(-1, 2)
        self.route_line = pts if pts is not None and len(pts) >= 2 else None
        self._route_dist = {}

    def route_distance(self, idx: int) -> float:
        """Distance of node idx from the route line (inf without a line), cached: nodes never move."""
        cache = self.__dict__.setdefault('_route_dist', {})
        d = cache.get(idx)
        if d is None:
            line = getattr(self, 'route_line', None)
            if line is None or idx not in self.nodes:
                return float('inf')
            a, b = line[:-1], line[1:]
            p = np.asarray(self.nodes[idx], dtype=np.float64)
            ab = b - a
            t = np.clip(np.einsum('ij,ij->i', p - a, ab) / np.maximum(np.einsum('ij,ij->i', ab, ab), 1e-12), 0.0, 1.0)
            d = cache[idx] = float(np.min(np.hypot(*(a + t[:, None] * ab - p).T)))
        return d

    def _route_cost(self, idx: int) -> float:
        """Extra cost of entering node idx in the path search: its distance from the route line
        (set_route_line), none without a line."""
        if getattr(self, 'route_line', None) is None:
            return 0.0
        return ROUTE_WEIGHT * min(self.route_distance(idx), ROUTE_SATURATION_M)

    def add_node(self, point_idx: int, x: float, y: float, gradient: float = 0.0, roughness: float = 0.0):
        """Add a node with its mean slope and roughness (used only as a last resort)."""
        self.nodes[point_idx] = (x, y)
        self.nodes_version = getattr(self, 'nodes_version', 0) + 1   # caches of edge_evaluation
        self.node_gradients[point_idx] = gradient
        self.node_roughness[point_idx] = roughness
        self.edges[point_idx] = []

    def set_robot_node(self, node_id, ignore_map_within_m: float = STOP_NODE_MAP_IGNORE_M):
        """Record the node the robot is in now (see STOP_NODE_MAP_IGNORE_M)."""
        self.robot_node = node_id
        self.robot_node_ignore_m = float(ignore_map_within_m)

    def set_allowed_nodes(self, node_ids=None):
        """
        Limit the path search to these nodes (None = no limit). Start and end are always
        allowed. Used by mission_prm.restrict_planning_to_explored_cells.
        """
        self.allowed_nodes = None if node_ids is None else set(node_ids)

    def path_length(self, path_ids) -> float:
        """Geometric length of a path, in metres."""
        if not path_ids or len(path_ids) < 2:
            return 0.0
        xy = np.array([self.nodes[i] for i in path_ids], dtype=np.float64)
        return float(np.sum(np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))))

    def anchor_node(self, x: float, y: float, global_map=None, edge_safety_margin: float = 0.0,
                    ignore_near_m: float = 0.0, connected_first: bool = False) -> Optional[int]:
        """
        The existing node to attach the position (x, y) to, without creating new ones.

        Not simply the nearest (after a stop halfway along an edge the nearest may lie beyond
        what stopped the robot): the nearest, within ANCHOR_SEARCH_M, that
          - with connected_first (the robot), has at least one edge: a node next to an
            obstacle loses all its edges in the live refresh, and attached there the robot is
            cut off from the graph;
          - has no infinite penalty;
          - is reachable in a straight line without passing over occupied cells of the global
            map (the first ignore_near_m around (x, y) do not count: the robot is there).
        If none has an edge, the same checks without it; if none passes, the nearest overall:
        the frontier decides anyway. A goal is attached without connected_first: a goal node
        without edges is a goal to change, not one to move.
        """
        if not self.nodes:
            return None
        ids = np.fromiter(self.nodes.keys(), dtype=np.int64, count=len(self.nodes))
        xy = np.array([self.nodes[int(i)] for i in ids], dtype=np.float64)
        d = np.hypot(xy[:, 0] - x, xy[:, 1] - y)
        order = np.argsort(d, kind='stable')
        for need_edge in ((True, False) if connected_first else (False,)):
            nid = self._anchor_pass(x, y, ids, xy, d, order, global_map, edge_safety_margin,
                                    ignore_near_m, need_edge)
            if nid is not None:
                return nid
        return int(ids[order[0]])

    def _anchor_pass(self, x, y, ids, xy, d, order, global_map, edge_safety_margin, ignore_near_m,
                     need_edge):
        for k in order:
            if d[k] > ANCHOR_SEARCH_M:
                break
            nid = int(ids[k])
            if need_edge and not self.edges.get(nid):
                continue
            if not np.isfinite(self.node_penalty(nid)):
                continue
            if global_map is not None and edge_safety_margin > 0.0 and d[k] > 1e-6:
                nx, ny = xy[k]
                n_s = max(OCCUPANCY_SAMPLES_MIN, int(np.ceil(d[k] * OCCUPANCY_SAMPLES_PER_M)) + 1)
                blocked = False
                for j in range(n_s):
                    t = j / (n_s - 1)
                    sx, sy = x + t * (nx - x), y + t * (ny - y)
                    if np.hypot(sx - x, sy - y) <= ignore_near_m:
                        continue
                    if global_map.is_occupied(sx, sy, safety_margin=edge_safety_margin):
                        blocked = True
                        break
                if blocked:
                    continue
            return nid
        return None

    def add_stop_node(self, x: float, y: float, global_map=None, edge_safety_margin: float = 0.0,
                      label: str = "stop", is_robot: bool = True) -> int:
        """
        The existing node to attach the position (x, y) to (see anchor_node): the graph does
        not grow during the mission. If is_robot, it also becomes the robot node.
        """
        nid = self.anchor_node(x, y, global_map, edge_safety_margin,
                               ignore_near_m=(ANCHOR_IGNORE_NEAR_M if is_robot else 0.0),
                               connected_first=is_robot)
        if nid is None:
            raise RuntimeError("add_stop_node: the graph has no nodes")
        if is_robot:
            self.set_robot_node(nid)
        nx, ny = self.nodes[nid]
        print(f"[NODE] {label}: attached to node {nid} at ({nx:.2f}, {ny:.2f}), "
              f"{float(np.hypot(nx - x, ny - y)):.2f} m from ({x:.2f}, {y:.2f}) -- no new node")
        return nid

    def mark_edge_invalid(self, idx1: int, idx2: int):
        """
        Mark an edge as blocked for the rest of the mission: no evaluation puts it back.
        Called by the main loop after a block confirmed up close by the safe frontier or a
        physical failure of the move.
        """
        key = (min(idx1, idx2), max(idx1, idx2))
        self.edge_validity[key] = False
        self.tracker_blocked_edges.add(key)   # forever: no refresh puts it back
        self.traversed_edges.discard(key)     # travelled in the past does not mean travelable now

        if idx2 in [n[0] for n in self.edges.get(idx1, [])]:
            self.edges[idx1] = [(n, w) for n, w in self.edges[idx1] if n != idx2]
        if idx1 in [n[0] for n in self.edges.get(idx2, [])]:
            self.edges[idx2] = [(n, w) for n, w in self.edges[idx2] if n != idx1]

    def compute_path_cost(self, path_ids, allow_direct_first_hop: bool = False):
        """
        Sum of the weights (with the penalties) along a sequence of nodes.

        allow_direct_first_hop: the first stretch, from the robot to the first waypoint, may
        not be a graph edge (after a SHORTCUT the robot goes straight to a node further
        ahead, on a stretch confirmed free by the frontier): it is counted as alpha * distance
        instead of as a broken plan.
        """
        if path_ids is None or len(path_ids) < 2:
            return 0.0
        total = 0.0
        for i in range(len(path_ids) - 1):
            a, b = path_ids[i], path_ids[i + 1]
            weight = None
            for n, w in self.edges.get(a, []):
                if n == b:
                    weight = w
                    break
            key = (min(a, b), max(a, b))
            if (weight is None and i == 0 and allow_direct_first_hop and a in self.nodes and b in self.nodes
                    and key not in self.tracker_blocked_edges and self.edge_validity.get(key) is not False):
                # Only for a stretch that has never been discarded: an edge just removed from the
                # graph (occupancy, slope, hazard, block) must trigger a replan.
                (xa, ya), (xb, yb) = self.nodes[a], self.nodes[b]
                weight = self.alpha * float(np.hypot(xb - xa, yb - ya))
            if weight is None:
                return float('inf')  # edge no longer exists (e.g. invalidated)
            # Same costs used by find_path_dijkstra: otherwise the stability check
            # would compare a penalized plan with an unpenalized one.
            total += self.effective_weight(a, b, weight, route=True)
        return total

    def find_path_dijkstra(self, start_idx: int, goal_idx: int,
                            current_path_ids: Optional[List[int]] = None,
                            margin: float = 0.0,
                            ignore_penalties: bool = False) -> Optional[List[int]]:
        """
        Shortest path between two nodes (Dijkstra), inside allowed_nodes. None if there is none:
        however long the way round, a path that exists is returned (whether a goal is worth
        it is for the goal choice to say).

        With current_path_ids (the plan being followed, starting from start_idx) and margin > 0,
        the new path is returned only if it costs at least `margin` less: avoids oscillating
        between almost equivalent ways because of weight noise. If it keeps the old plan it
        returns current_path_ids unchanged: for the caller it is "stable plan", not "no
        path".
        """
        if start_idx not in self.nodes or goal_idx not in self.nodes:
            return None
        new_path = self._dijkstra(start_idx, goal_idx, ignore_penalties)
        if current_path_ids is None or margin <= 0.0:
            return new_path
        return self._stable_plan(current_path_ids, new_path, margin)

    def costs_from(self, start_idx, allowed=None, stop=None, ignore_penalties=False, heuristic=None, route=False):
        """
        The search on the graph (Dijkstra) from start_idx, on the edges of finite cost: geometric
        weight + cost layer (effective_weight; ignore_penalties: the weight only). allowed(v):
        may node v be entered (None: every node). stop(u): the search ends at the first node
        settled for which it is true. Returns (dist, parents, the node it stopped at or None):
        dist has every node reached (settled or not), parents the way back.
        Used by the path (find_path_dijkstra), by reachable_count and by the cell rules.
        heuristic(v): a lower bound of the cost from v to the target (A*); the queue is ordered
        by cost + heuristic, dist stays the real cost. route: add the distance
        added by _route_cost (the path search only).
        """
        dist, parents = {start_idx: 0.0}, {start_idx: None}
        h = heuristic if heuristic is not None else (lambda _v: 0.0)
        pq, done = [(h(start_idx), start_idx)], set()
        while pq:
            _f, u = heapq.heappop(pq)
            if u in done:
                continue
            d = dist[u]
            done.add(u)
            if stop is not None and stop(u):
                return dist, parents, u
            for v, weight in self.edges.get(u, []):
                if v in done or (allowed is not None and not allowed(v)):
                    continue
                # Cost = geometric + cost layer: an impassable edge or node has infinite
                # penalty and the search does not cross it.
                w = weight if ignore_penalties else self.effective_weight(u, v, weight, route)
                if not np.isfinite(w):
                    continue
                nd = d + w
                if nd < dist.get(v, float('inf')):
                    dist[v], parents[v] = nd, u
                    heapq.heappush(pq, (nd + h(v), v))
        return dist, parents, None

    @staticmethod
    def path_to(parents, node):
        """The ids from the start of costs_from to node."""
        path = []
        while node is not None:
            path.append(node)
            node = parents[node]
        return path[::-1]

    def why_no_path(self, start_idx, goal_idx):
        """Why find_path_dijkstra(start_idx, goal_idx) is None, for the log: the path exists only
        through nodes outside allowed_nodes (cells not explored, mission_prm.planning_cells),
        or the graph is really split (every connecting edge out: occupancy, slope, live scan,
        blocked)."""
        if start_idx not in self.nodes or goal_idx not in self.nodes:
            return "a node does not exist"
        if self.allowed_nodes is not None:
            allowed, self.allowed_nodes = self.allowed_nodes, None
            try:
                free = self._dijkstra(start_idx, goal_idx)
            finally:
                self.allowed_nodes = allowed
            if free is not None:
                return (f"a path exists only through cells not explored ({len(free) - 1} edges, "
                        f"{self.path_length(free):.1f} m)")
        return ("the graph is split between the two: every connecting edge is out (occupancy, slope, "
                "live scan or blocked)")

    def reachable_from(self, start_idx, global_map=None, edge_safety_margin=0.0):
        """
        reachable(x, y) -> bool: has the node (x, y) is attached to (anchor_node) a path from
        start_idx, as find_path_dijkstra(start_idx, node) would answer -- inside allowed_nodes --
        with one search for all the points asked (the goal choice asks
        dozens of points of a cell; with no reachable point, every one cost a whole Dijkstra).
        The path to a node from a search run to the end is the one a search stopped at that
        node finds. A node outside allowed_nodes (the goal is always allowed) gets its own search.
        """
        allowed = self.allowed_nodes
        if start_idx not in self.nodes:
            return lambda px, py: False
        _dist, parents, _end = self.costs_from(
            start_idx, allowed=None if allowed is None else (lambda v: v in allowed))

        def reachable(px, py):
            nid = self.anchor_node(px, py, global_map, edge_safety_margin)
            if nid is None:
                return False
            if allowed is not None and nid not in allowed and nid != start_idx:
                return self.find_path_dijkstra(start_idx, nid) is not None
            return nid in parents
        return reachable

    def _dijkstra(self, start_idx, goal_idx, ignore_penalties=False):
        """Minimum-cost path start -> goal (list of ids), None if there is none. Inside
        allowed_nodes (see set_allowed_nodes); the goal is always allowed."""
        allowed = self.allowed_nodes
        _dist, parents, end = self.costs_from(
            start_idx, allowed=None if allowed is None else (lambda v: v in allowed or v == goal_idx),
            stop=lambda u: u == goal_idx, ignore_penalties=ignore_penalties,
            heuristic=self._path_heuristic(goal_idx), route=True)
        return None if end is None else self.path_to(parents, end)

    def _path_heuristic(self, goal_idx):
        """Lower bound of the cost from a node to goal_idx for the path search; None = none
        (Dijkstra)."""
        return None

    def _stable_plan(self, current_path_ids, new_path, margin):
        """Stability check: the new path only if it costs at least `margin` less than the plan
        being followed, or if that plan is broken (an edge got invalidated)."""
        current_cost = self.compute_path_cost(current_path_ids, allow_direct_first_hop=True)
        if new_path is None:
            return current_path_ids if current_cost != float('inf') else None
        if current_cost == float('inf'):
            return new_path
        new_cost = self.compute_path_cost(new_path)
        if new_cost < current_cost * (1.0 - margin):
            return new_path
        return current_path_ids

    def reachable_count(self, start_idx: int, limit: int) -> int:
        """
        How many nodes are reachable from start_idx with the same rules as find_path_dijkstra
        (edges with finite cost, inside allowed_nodes), stopping at `limit`. Used to understand,
        when a goal no longer has a path, whether the goal or the robot is isolated.
        """
        if start_idx not in self.nodes:
            return 0
        allowed, settled = self.allowed_nodes, [0]

        def enough(_u):
            settled[0] += 1
            return settled[0] >= limit
        self.costs_from(start_idx, allowed=None if allowed is None else (lambda v: v in allowed), stop=enough)
        return min(settled[0], limit)

    def get_node_position(self, node_idx: int) -> Optional[Tuple[float, float]]:
        """Node position (x, y), None if it does not exist."""
        return self.nodes.get(node_idx)


# =========================================================================================
# Graph functions used by the navigation loop
# =========================================================================================
def mark_edge_blocked_soft(prm, idx1, idx2):
    """
    Remove an edge from the graph now, without condemning it forever.

    PRM.mark_edge_invalid() also puts it in `tracker_blocked_edges`, which is never
    recreated -- neither by the refresh nor by the edge rebuild. Right for a block
    confirmed by three still scans; wrong for [EARLY], which discards after one
    scan: a marginal obstacle seen once would isolate a node for the whole mission.

    Here only the edge and its validity are removed: at the next re-evaluation, if the fresh
    data says it is free, the edge comes back -- which is exactly the return behaviour
    refresh_local_edge_weights was written to have.
    """
    key = (min(idx1, idx2), max(idx1, idx2))
    # Discarding an edge changes the plan, so at the next turn the edge refresh must be
    # done (see event refresh in cell_attempt.CellAttempt._scan_and_graph).
    prm.needs_refresh = True
    prm.edge_validity[key] = False
    prm.traversed_edges.discard(key)
    prm.edges[idx1] = [(n, w) for n, w in prm.edges.get(idx1, []) if n != idx2]
    prm.edges[idx2] = [(n, w) for n, w in prm.edges.get(idx2, []) if n != idx1]


def prune_prm_nodes_in_obstacles(prm, snap, min_clearance_m=None):
    """
    Discard from the graph the nodes that fall inside an obstacle.

    The edges crossing occupied cells are vetoed (_occupancy_blocked), but the nodes are
    born from the lattice before the robot has seen anything: a node inside an obstacle
    would remain a destination or waypoint, to be discovered only on the spot.

    Threshold min_clearance_m = FRONTIER_CLEARANCE_M (0.30): below that the body centre
    does not fit and the frontier will never get there, so the node is useless both as a
    destination and as a waypoint.

    Discarded only where the cell has really been observed: unknown is not occupied (the
    same rule by which the frontier tells 'end_of_data' from 'obstacle'). A node outside the
    window or never seen stays where it is and will be judged when it is seen.

    Re-evaluated at every loop, so a node found to be inside a wall drops at once; and
    since the edges are removed NON-permanently, a node misjudged by a noisy reading comes
    back into play when the fresh data contradicts it.

    The scan window contains only a small part of the graph (~7%), and the discard is
    soft: at the next refresh the edges come back.
    """
    if min_clearance_m is None:
        min_clearance_m = P.PRM_NODE_MIN_CLEARANCE_M
    ids = [nid for nid in prm.nodes if prm.edges.get(nid)]   # already isolated: nothing to remove
    if not ids:
        return []
    xy = np.array([prm.nodes[nid] for nid in ids], dtype=np.float64)
    rows, cols, inside = safe_frontier._cells(snap, xy[:, 0], xy[:, 1])
    bad = np.zeros(len(ids), dtype=bool)
    if np.any(inside):
        r, c = rows[inside], cols[inside]
        bad[inside] = snap.seen[r, c] & (snap.obstacle_dist[r, c] < min_clearance_m)
    pruned = []
    for k in np.nonzero(bad)[0]:
        nid = ids[int(k)]
        for nb in [n for n, _ in prm.edges.get(nid, [])]:
            mark_edge_blocked_soft(prm, nid, nb)
        pruned.append(nid)
    return pruned


def update_obstacle_costs(prm, snap, global_map=None):
    """
    The obstacle cost of every node with edges (prm.node_obstacle_cost, read by node_penalty):
    d, the distance to the nearest obstacle, from the scan where it sees the node, otherwise
    from the free space the global map remembers (GlobalGrid.clearance); a node never seen has
    no cost (unknown is not an obstacle, as for the pruning). cost = OBSTACLE_COST_W_M *
    ((OBSTACLE_COST_D0_M - d) / OBSTACLE_COST_D0_M)^2 for d < D0. Recomputed at every refresh of
    the graph, like the pruning. Returns the number of nodes with a cost.
    """
    d0 = OBSTACLE_COST_D0_M
    ids = [nid for nid in prm.nodes if nid >= 0 and prm.edges.get(nid)]
    costs = {}
    if ids:
        xy = np.array([prm.nodes[nid] for nid in ids], dtype=np.float64)
        rows, cols, inside = safe_frontier._cells(snap, xy[:, 0], xy[:, 1])
        live = inside & snap.seen[rows, cols]
        for k, nid in enumerate(ids):
            if live[k]:
                d = float(snap.obstacle_dist[rows[k], cols[k]])
            elif global_map is not None:
                d = global_map.clearance(xy[k, 0], xy[k, 1])
                if d is None:
                    continue
            else:
                continue
            if d < d0:
                costs[nid] = OBSTACLE_COST_W_M * ((d0 - max(d, 0.0)) / d0) ** 2
    prm.node_obstacle_cost = costs
    return len(costs)
