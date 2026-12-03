"""
How the robot gets to the next goal: in cruise from where it is, or with GraphNav to a waypoint
first. One decision, for every goal source, used by the mission loop
(exploration.Mission._go) and by the next goal prepared while walking
(attempt_cruise._prepare_next_cell): two places deciding it apart once stopped the cruise for a
GraphNav trip the loop then never made (frontier, Isaac 30-11 15:16 and 15:20).

GraphNav is for long ways: on the real robot it localizes on its waypoints and corrects the
drift of the VISION odometry, which a long cruise alone accumulates. A way costing at most
GRAPHNAV_MIN_WAY_M (metres on flat ground, Choice.near) is walked in cruise. Longer: GraphNav to
the waypoint nearest to the goal, then the cruise from there, but only if that brings the robot
nearer to the goal than it is now by more than GOAL_REACHED_TOLERANCE_M: not with the robot
already at the waypoint (Isaac 30-11 17:42: a GraphNav trip of 0.0 m, then a turn on the spot
for the arrival heading), nor towards a waypoint no nearer to the goal than the robot.

GRAPHNAV_MIN_WAY_M is provisional (30-11: 8 m, 4 m before): to be set in the field with
drift.csv; the simulated GraphNav has no drift, so the simulator only shows its cost.
"""
import numpy as np

from spot_explorer import config as P

GRAPHNAV_MIN_WAY_M = 8.0


class Choice:
    """The next goal of a goal source (serpentine, frontier): the cell that contains it, the
    cost of the way to it, its graph node and position."""
    __slots__ = ('row', 'col', 'rank', 'length', 'entry', 'edge', 'node', 'node_xy', 'near', 'waypoint')

    def __init__(self, row, col, rank, length, entry, edge, node, node_xy):
        self.row, self.col, self.rank = int(row), int(col), int(rank)
        self.length, self.entry, self.edge = float(length), entry, edge
        self.node, self.node_xy = node, node_xy
        self.near = self.length <= GRAPHNAV_MIN_WAY_M
        self.waypoint = None


def graphnav_waypoint(robot_xy, choice, waypoints):
    """
    The waypoint to go to with GraphNav before the attempt on choice (a Choice), or
    None to go in cruise from here; with the reason, for the log. waypoints: the data of
    map_recording.manual_waypoints() (dicts with x, y), any order.
    """
    if choice.near:
        return None, f"way {choice.length:.1f} m, at most {GRAPHNAV_MIN_WAY_M:.0f}: in cruise"
    if not waypoints:
        return None, f"way {choice.length:.1f} m but no GraphNav waypoint: in cruise"
    gx, gy = (float(v) for v in choice.node_xy)
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    wp = min(waypoints, key=lambda w: np.hypot(w['x'] - gx, w['y'] - gy))
    wp_goal, robot_goal = float(np.hypot(wp['x'] - gx, wp['y'] - gy)), float(np.hypot(rx - gx, ry - gy))
    to_wp = float(np.hypot(wp['x'] - rx, wp['y'] - ry))
    name = wp.get('name', '?')
    if wp_goal >= robot_goal - P.GOAL_REACHED_TOLERANCE_M:
        return None, (f"way {choice.length:.1f} m, but {name}, the waypoint nearest to the goal "
                      f"({to_wp:.2f} m from the robot), is {wp_goal:.1f} m from it, the robot "
                      f"{robot_goal:.1f} m: GraphNav would not bring it nearer, in cruise")
    return wp, (f"way {choice.length:.1f} m, more than {GRAPHNAV_MIN_WAY_M:.0f}: GraphNav to {name}, "
                f"{wp_goal:.1f} m from the goal ({to_wp:.1f} m from the robot)")
