"""Outcomes of an attempt's cruise, the "goal already seen" test and the battery checks it shares
(see goal_attempt.py)."""
import numpy as np

from spot_explorer.records import MISSION_CTX
from spot_explorer import config as P


# Outcomes of a cruise (attempt_cruise._cruise, read by GoalAttempt.run).
CONTINUE = "continue"   # the cruise ended for an exception: a new cruise from here
STOP = "stop"           # the attempt ends: the final position decides (GoalAttempt._finish)
FAILED = "failed"       # the attempt failed

# What a goal was chosen to see (goal_seen_fraction), seen for at least this share in the
# global map: nothing left to see there. The serpentine skips such a point at the choice, the
# cruise leaves such a goal while walking (attempt_cruise._handoff_why).
GOAL_SEEN_FRACTION = 0.90


def disc_seen_fraction(global_map, x, y, radius, step=0.1):
    """Share of the disc of `radius` around (x, y) already observed in the global map (free or
    occupied); 0 without a map."""
    if global_map is None:
        return 0.0
    u = np.arange(-radius + step / 2.0, radius, step)
    U, V = np.meshgrid(u, u)
    inside = U ** 2 + V ** 2 <= radius ** 2
    return float(np.mean(global_map.seen_many(x + U[inside], y + V[inside], P.SEEN_RANGE_M)))


def goal_seen_fraction(env, global_map, goal_xy):
    """Share already seen of what the goal at goal_xy was chosen to see: one test for the choice
    and for the walk towards it (attempt_cruise._handoff_why: the goal is left, the next one
    prepared, as soon as this reaches GOAL_SEEN_FRACTION). The goal source says it
    (env._goal_rules.goal_area(x, y) -> (x, y, radius) of a disc, as the serpentine points).
    None without one (the frontier goals: a node next to the unseen, no area of its own)."""
    rules = getattr(env, '_goal_rules', None)
    if goal_xy is None or not hasattr(rules, 'goal_area'):
        return None
    area = rules.goal_area(float(goal_xy[0]), float(goal_xy[1]))
    return None if area is None else disc_seen_fraction(global_map, *area)


def battery_return_due(where=None):
    """One battery reading (see battery.BatteryMonitor.check): True if the mission must stop
    exploring and return. False if there is no monitor."""
    monitor = MISSION_CTX.get('battery')
    return monitor.check(where) if monitor is not None else False


def battery_low():
    """Like battery_return_due but without reading: only if the return has already been decided."""
    monitor = MISSION_CTX.get('battery')
    return monitor is not None and monitor.return_due
