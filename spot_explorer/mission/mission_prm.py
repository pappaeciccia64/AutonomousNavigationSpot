"""The mission graph during the mission: PRM construction and edge update (see
planning/mission_graph.py for the graph itself)."""

from spot_explorer import config as P
from spot_explorer.perception import geometry
from spot_explorer.planning import roadmap
from spot_explorer.planning.mission_graph import build_mission_graph


def build_mission_prm(env, verbose=True):
    """
    Create the mission graph (the points of the area and random nodes, see
    planning/graph_nodes.py) and the PRM with its nodes, from the mission area and the starting
    pose `env` already holds (set_origin must be done before). Returns the PRM; the
    MissionGraph is prm.mission_graph.
    The EDGES are not created here: they need the terrain data, see rebuild_prm_edges.
    """
    mg = build_mission_graph(
        env, min_edge_length=P.PRM_MIN_EDGE_M, max_edge_length=P.PRM_MAX_EDGE_M,
        connection_radius=P.PRM_CONNECTION_RADIUS_M, verbose=verbose)
    prm = roadmap.PRM(min_edge_length=P.PRM_MIN_EDGE_M, max_edge_length=mg.reach_m,
                      connection_radius=P.PRM_CONNECTION_RADIUS_M)
    prm.mission_graph = mg          # rebuild_prm_edges reads it again
    mg.into_prm(prm)
    return prm


def rebuild_prm_edges(prm, global_map, incremental=True):
    """
    Re-evaluate the PRM edges on the current data, on the pairs already computed
    (see mission_graph.MissionGraph.add_edges_to_prm). Vetoes and weights are computed by
    PRM._evaluate_and_add_edge. incremental=False forces the full build (same result:
    test_replay.py checks it).
    """
    return prm.mission_graph.add_edges_to_prm(
        prm, global_map=global_map,
        edge_safety_margin=geometry.PRM_EDGE_SAFETY_MARGIN_M,
        incremental=incremental)
