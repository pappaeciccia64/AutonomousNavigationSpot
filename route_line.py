"""
Route of the visit in the path search WITH THE CELLS: the main code sets the route line only
with the frontier goals (run_mission.py --goals frontier, PRM.set_route_line); this variant
sets it with the cells too, to compare (every node entered costs roadmap.ROUTE_WEIGHT x its
distance from the line through the cell centres, saturated at roadmap.ROUTE_SATURATION_M).
Until 26-11 the route cost itself lived here; it is in the main code since then.
"""
from spot_explorer.mission import exploration
from spot_explorer.planning import roadmap
from hook import chain, replace

DESCRIPTION = "cells: path search with the distance from the route of the visit (as --goals frontier does)"
WEIGHT = roadmap.ROUTE_WEIGHT
SATURATION_M = roadmap.ROUTE_SATURATION_M


def apply():
    init = exploration.Mission.__init__

    def __init__(self, *a, **k):
        init(self, *a, **k)
        self.prm.set_route_line([self.env.get_world_position_from_cell(r, c) for r, c in self.path])
    old = (roadmap.ROUTE_WEIGHT, roadmap.ROUTE_SATURATION_M)
    roadmap.ROUTE_WEIGHT, roadmap.ROUTE_SATURATION_M = WEIGHT, SATURATION_M
    return chain(replace(exploration.Mission, '__init__', __init__),
                 lambda: setattr(roadmap, 'ROUTE_WEIGHT', old[0]) or setattr(roadmap, 'ROUTE_SATURATION_M', old[1]))
