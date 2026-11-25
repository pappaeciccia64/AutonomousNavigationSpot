"""
The detour cap the main code had until 25-11: a path longer than RATIO * straight line +
SLACK counts as "no path" (the cell or goal is given up and tried later from another side).
Removed from the main code on 25-11 (user): the navigation goes wherever a path exists; whether
a goal is worth it is for the goal choice to say (tests/test_any_goal.py found reachable goals
refused by it).
"""
import numpy as np

from spot_explorer.planning import roadmap
from hook import chain, replace

DESCRIPTION = "detour cap: a path longer than 2 x straight line + 1 m is 'no path' (main code until 25-11)"

RATIO = 2.0
SLACK_M = 1.0


def _too_long(prm, path):
    if not path or len(path) < 2:
        return False
    (sx, sy), (gx, gy) = prm.nodes[path[0]], prm.nodes[path[-1]]
    limit = RATIO * float(np.hypot(gx - sx, gy - sy)) + SLACK_M
    plen = prm.path_length(path)
    if plen > limit:
        print(f"[DETOUR] Path {path[0]}->{path[-1]} {plen:.1f} m long, beyond the cap of {limit:.1f} m: "
              f"I consider it impracticable.")
        return True
    return False


def apply():
    find = roadmap.PRM.find_path_dijkstra
    reach = roadmap.PRM.reachable_from

    def find_path_dijkstra(self, start_idx, goal_idx, current_path_ids=None, margin=0.0, ignore_penalties=False):
        new_path = self._dijkstra(start_idx, goal_idx, ignore_penalties) \
            if start_idx in self.nodes and goal_idx in self.nodes else None
        if new_path is not None and _too_long(self, new_path):
            return None if current_path_ids is None or margin <= 0.0 else self._stable_plan(current_path_ids, None, margin)
        return find(self, start_idx, goal_idx, current_path_ids=current_path_ids, margin=margin,
                    ignore_penalties=ignore_penalties)

    def reachable_from(self, start_idx, global_map=None, edge_safety_margin=0.0):
        base = reach(self, start_idx, global_map, edge_safety_margin)

        def reachable(px, py):
            if not base(px, py):
                return False
            nid = self.anchor_node(px, py, global_map, edge_safety_margin)
            return nid is not None and find_path_dijkstra(self, start_idx, nid) is not None
        return reachable

    return chain(replace(roadmap.PRM, 'find_path_dijkstra', find_path_dijkstra),
                 replace(roadmap.PRM, 'reachable_from', reachable_from))
