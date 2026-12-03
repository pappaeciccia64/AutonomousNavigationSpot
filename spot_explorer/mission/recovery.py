"""Getting away after a fall: the walked retreat along the way the robot came."""
import numpy as np

from spot_explorer.robot import motion
from spot_explorer.robot import connection
from spot_explorer.planning import safe_frontier


from spot_explorer import config as P
from spot_explorer.records import TrajectoryLog
from spot_explorer import missionLog as ML



# =========================================================================
# The walked retreat after a fall
# =========================================================================


def retreat_along_traveled_path(env, robot_state_client, command_client,
                                max_segments=P.RETREAT_MAX_SEGMENTS,
                                mobility_kwargs=None,
                                pts=None, obstacle_mask=None):
    """
    Retreat: go back over its own steps walking BACKWARDS, without ever turning. After a
    fall (goal_attempt).

    When the robot gets into a narrow space and there is no longer a path towards the goal
    from there, turning around is not a way out -- it needs space that is not there at that
    point. Backing up instead retraces the gap it came in through, which by construction
    was wide enough to pass. And backing up along the body axis is not sideways walking:
    the footprint stays 0.50 m wide.

    The points it passed through are already recorded in env._traveled_arcs, filled at
    every completed move. They are retraced backwards, one by one, keeping the current
    heading (see motion.move_to_world_point_without_turning).

    If `pts` and `obstacle_mask` of the current scan are passed, every leg is first checked
    on the fresh data: having passed there shortly before is a very good hint, not a
    guarantee, and it makes no sense to back into something that in the meantime is seen
    occupied. In that case the retreat stops there and says so.

    Returns:
        (segments_travelled: int, total_distance: float)
    """
    mobility_kwargs = mobility_kwargs or {}
    traveled = getattr(env, '_traveled_arcs', None)
    if not traveled:
        ML.recovery_retreat_travelled_leg_recorded_do()
        return 0, 0.0

    done, total = 0, 0.0
    for _ in range(max_segments):
        if not traveled:
            ML.recovery_retreat_recorded_travelled_legs_exhausted()
            break

        from_x, from_y, to_x, to_y = traveled[-1]
        robot_x, robot_y, _, _ = connection.getPosition(robot_state_client)
        seg_len = float(np.hypot(from_x - robot_x, from_y - robot_y))

        gap = float(np.hypot(to_x - robot_x, to_y - robot_y))
        if gap > P.RETREAT_CONTINUITY_M:
            ML.recovery_retreat_am_where_last_recorded(gap)
            del traveled[:]
            break
        if seg_len > P.RETREAT_MAX_SEGMENT_M:
            ML.recovery_retreat_way_back_leg_long(seg_len)
            break

        if seg_len < P.RETREAT_MIN_SEGMENT_M:
            # Leg too short to be worth a command of its own: consume it and continue.
            traveled.pop()
            continue

        if pts is not None and obstacle_mask is not None:
            if safe_frontier.is_arc_in_fov(robot_x, robot_y, from_x, from_y, pts):
                status = safe_frontier.verify_arc_safety(robot_x, robot_y, from_x, from_y,
                                                           pts, obstacle_mask)
                if status == 'blocked':
                    ML.recovery_retreat_way_back_leg_towards(from_x, from_y)
                    break

        ML.recovery_retreat_leg_going_back_towards(max_segments, from_x, from_y, seg_len, done)
        with TrajectoryLog(robot_state_client, 'retreat', (from_x, from_y)):
            success, dist = motion.move_to_world_point_without_turning(
                from_x, from_y, "vision", command_client, robot_state_client, **mobility_kwargs)
        total += dist
        traveled.pop()

        if not success:
            ML.recovery_retreat_way_back_stopped_after(dist)
            break
        done += 1

    if done:
        ML.recovery_retreat_completed_legs_travelled_backwards(done, total)
    else:
        ML.recovery_retreat_leg_travelled()
    return done, total
