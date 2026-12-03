"""The mission graph during the mission: PRM construction, edge update, cells allowed for
planning, reachability of a cell (see planning/mission_graph.py for the graph itself)."""

from spot_explorer import config as P
from spot_explorer.perception import geometry
from spot_explorer.planning import roadmap
from spot_explorer.planning.mission_graph import build_mission_graph
from spot_explorer import missionLog as ML


# =========================================================================================
# The graph during the mission: PRM construction, edge update, cells
# allowed for planning
# =========================================================================================
def build_mission_prm(env, verbose=True):
    """
    Create the mission graph (lattice or random nodes, see MISSION_GRAPH_SAMPLING) and the
    PRM with its nodes, from the mission size and the starting pose `env` already holds
    (set_origin must be done before).

    Returns (prm, sampler, mission_lattice): `sampler` gives the nodes cell by cell (see
    mission_graph.LatticeSampler), `mission_lattice` is the MissionGraph.
    The EDGES are not created here: they need the terrain data, see rebuild_prm_edges.
    """
    mg = build_mission_graph(
        env=env, spacing_m=P.MISSION_LATTICE_SPACING_M, rings=P.MISSION_LATTICE_RINGS,
        min_edge_length=P.PRM_MIN_EDGE_M, max_edge_length=P.PRM_MAX_EDGE_M,
        connection_radius=P.PRM_CONNECTION_RADIUS_M, verbose=verbose,
        sampling=P.MISSION_GRAPH_SAMPLING, distribution=P.MISSION_RANDOM_DISTRIBUTION,
        density_per_m2=P.MISSION_RANDOM_DENSITY, seed=P.MISSION_RANDOM_SEED)
    prm = roadmap.PRM(min_edge_length=P.PRM_MIN_EDGE_M, max_edge_length=mg.reach_m,
                      connection_radius=P.PRM_CONNECTION_RADIUS_M)
    prm.mission_graph = mg          # rebuild_prm_edges reads it again
    mg.into_prm(prm)
    return prm, mg.as_sampler(), mg


def node_cells(prm, env):
    """
    {node id: (row, column)}. From the lattice when there is one (mission_graph.node_cell,
    same rule as env.get_cell_from_world), otherwise from env. Cached on the PRM: the nodes
    do not change during the mission.
    """
    cache = getattr(prm, '_node_cell_cache', None)
    if cache is None:
        cache = {}
        prm._node_cell_cache = cache
    mg = getattr(prm, 'mission_graph', None)
    for nid, (x, y) in prm.nodes.items():
        if nid in cache:
            continue
        if mg is not None and 0 <= nid < mg.n_nodes:
            r, c = mg.node_cell[nid]
            cache[nid] = (int(r), int(c))
        else:
            cache[nid] = tuple(int(v) for v in env.get_cell_from_world(x, y))
    return cache




def rebuild_prm_edges(prm, global_map, incremental=True):
    """
    Re-evaluate the PRM edges on the current data, on the lattice pairs already computed
    (see mission_graph.MissionGraph.add_edges_to_prm). Vetoes and weights are computed by
    PRM._evaluate_and_add_edge. incremental=False forces the full build (same result:
    test_replay.py checks it).
    """
    return prm.mission_graph.add_edges_to_prm(
        prm, global_map=global_map,
        edge_safety_margin=geometry.PRM_EDGE_SAFETY_MARGIN_M,
        incremental=incremental)
