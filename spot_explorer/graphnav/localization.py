"""Where GraphNav thinks the robot is: localization state, re-anchoring when lost, odometry drift measurement."""
import time
import numpy as np
from bosdyn.client.frame_helpers import get_odom_tform_body
from bosdyn.client.math_helpers import SE3Pose
from bosdyn.api.graph_nav import graph_nav_pb2 as _graph_nav_pb2
from spot_explorer import config as P
from spot_explorer.robot import connection
from spot_explorer.records import MISSION_STATS, append_csv
from spot_explorer.robot.errors import ROBOT_ERRORS, describe
from bosdyn.api.graph_nav import nav_pb2 as _nav_pb2
from spot_explorer import missionLog as ML

_DRIFT_COLUMNS = ['time', 'where', 'waypoint', 'age_s', 'dx', 'dy', 'd', 'gn_x', 'gn_y', 'vision_x',
                  'vision_y']


def graphnav_localization(recordingInterface):
    """GraphNav localizer state as a dict, or None if unreadable. Does not download the graph."""
    try:
        st = recordingInterface._graph_nav_client.get_localization_state()
    except ROBOT_ERRORS as e:
        return {'error': str(e)}
    loc = st.localization
    out = {'wp_id': loc.waypoint_id or None, 'is_lost': None}
    try:
        has_ld = st.HasField('lost_detector_state')
    except ValueError:
        has_ld = False      # SDK without a loss detector
    if has_ld:
        ld = st.lost_detector_state
        out.update(is_lost=bool(ld.is_lost),
                   accepted=int(ld.total_num_accepted_localizations),
                   rejected=int(ld.total_num_rejected_localizations),
                   rej_since=int(ld.num_rejected_localizations_since_accepted),
                   dist_rej=float(ld.distance_traveled_with_rejected_localization),
                   bad_edges=int(ld.num_consecutive_bad_edges))
    return out


def graphnav_log_drift(recordingInterface, robot_state_client, where):
    """
    Odometry drift, measured at every GraphNav arrival. GraphNav localizes on the
    waypoint's scans and says where the body is relative to it (waypoint_tform_body);
    composing it with the VISION pose the waypoint had when we created it gives where the
    robot should be in VISION without drift. The difference from the current VISION pose is
    the drift accumulated since the waypoint was created: the same drift that shifts, in our
    global maps (built in VISION), what was seen many minutes earlier.

    Measurement only: nothing is corrected. Only measurable on waypoints we created (cell
    waypoints and breadcrumbs), whose VISION pose is known. Never raises to the caller.
    """
    try:
        loc = recordingInterface._graph_nav_client.get_localization_state().localization
        wid = loc.waypoint_id
        poses = getattr(recordingInterface, 'waypoint_poses', None) or {}
        hit = next(((n, p) for n, p in poses.items() if p.get('waypoint_id') == wid), None)
        if not wid or hit is None:
            ML.localization_drift_localized_automatic_spot_waypoint(where)
            return None
        name, wp = hit
        b = loc.waypoint_tform_body.position
        c, sn = np.cos(wp['yaw']), np.sin(wp['yaw'])
        gx = wp['x'] + c * b.x - sn * b.y
        gy = wp['y'] + sn * b.x + c * b.y
        rx, ry, _, _ = connection.getPosition(robot_state_client)
        dx, dy = rx - gx, ry - gy
        d = float(np.hypot(dx, dy))
        age = time.time() - wp['t'] if wp.get('t') else float('nan')
        MISSION_STATS['drift_samples'] += 1
        MISSION_STATS['drift_max_m'] = max(MISSION_STATS['drift_max_m'], d)
        MISSION_STATS['drift_last_m'] = d
        ML.localization_drift_localized_created_min_ago(where, name, d, dx, dy, age)
        append_csv("drift.csv", _DRIFT_COLUMNS,
                    [[time.time(), where, name, round(age, 1), round(dx, 4), round(dy, 4), round(d, 4),
                      round(gx, 4), round(gy, 4), round(rx, 4), round(ry, 4)]])
        return d
    except ROBOT_ERRORS as e:
        ML.localization_drift_measurement_failed(where, e)
        return None


def graphnav_is_lost(loc):
    return bool(loc) and (loc.get('is_lost') is True or ('error' not in loc and not loc.get('wp_id')))


def graphnav_log_localization(env, recordingInterface, robot_state_client, where, force=False):
    """
    [LOCALIZZAZIONE] line: printed only if the state changes (lost yes/no, localizations
    rejected since the last accepted one, bad edges in a row) or with force=True. Also
    reports the tier of the leg just done and the current body pitch, to see whether the
    loss happens in crawl or uphill. Never raises.
    """
    if recordingInterface is None:
        return None
    loc = graphnav_localization(recordingInterface)
    if loc is None:
        return None
    if 'error' in loc:
        ML.localization_localization_state_readable_error(where, loc)
        return loc
    key = (loc.get('is_lost'), bool(loc.get('wp_id')), (loc.get('rej_since') or 0) > 0,
           (loc.get('bad_edges') or 0) > 0)
    prev = getattr(env, '_loc_key', None) if env is not None else None
    if env is not None:
        env._loc_key = key
    if not force and key == prev:
        return loc
    pitch = float('nan')
    try:
        q = connection.getPosition(robot_state_client)[3]
        pitch = float(np.degrees(np.arcsin(np.clip(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0))))
    except ROBOT_ERRORS:
        pass
    if loc.get('is_lost') is None:
        det = "loss detector not available"
    else:
        det = (f"localizations accepted {loc['accepted']}, rejected {loc['rejected']} "
               f"({loc['rej_since']} since the last accepted, {loc['dist_rej']:.1f} m done like that), "
               f"bad edges in a row {loc['bad_edges']}")
    loc_state = ("PERSO" if loc.get('is_lost') else
             (f"localized on {wp_name_by_id(recordingInterface, loc['wp_id'])}" if loc.get('wp_id')
              else "NOT localized"))
    ML.localization_localization_last_step_last_tier(where, loc_state, det, pitch)
    return loc


def graphnav_relocalize(recordingInterface, robot_state_client, why=""):
    """
    Re-anchor GraphNav on the nearest waypoint (according to our vision poses). The
    initial guess is waypoint_tform_ko (from the graph) * ko_tform_body (now): the same
    odometry Spot recorded the waypoint with. True if Spot accepts.
    """
    try:
        rx, ry, _, _ = connection.getPosition(robot_state_client)
        poses = getattr(recordingInterface, 'waypoint_poses', None) or {}
        cands = sorted(((float(np.hypot(p['x'] - rx, p['y'] - ry)), name, p['waypoint_id'])
                        for name, p in poses.items() if p.get('waypoint_id')), key=lambda c: c[0])
        if not cands:
            ML.localization_localization_re_anchoring_waypoint_ours(why)
            return False
        d_wp, name, wp_id = cands[0]
        if d_wp > P.GRAPHNAV_RELOC_MAX_WP_DIST_M:
            ML.localization_localization_re_anchoring_nearest_waypoint(why, name, d_wp)
            return False
        graph = recordingInterface._get_graph()
        wp = next((w for w in graph.waypoints if w.id == wp_id), None) if graph else None
        if wp is None:
            graph = recordingInterface._get_graph(force_refresh=True)
            wp = next((w for w in graph.waypoints if w.id == wp_id), None) if graph else None
        if wp is None:
            ML.localization_localization_re_anchoring_graph(why, name)
            return False
        state = robot_state_client.get_robot_state()
        odom_tform_body = get_odom_tform_body(state.kinematic_state.transforms_snapshot)
        guess = SE3Pose.from_proto(wp.waypoint_tform_ko) * odom_tform_body
        loc = _nav_pb2.Localization()
        loc.waypoint_id = wp.id
        loc.waypoint_tform_body.CopyFrom(guess.to_proto())
        recordingInterface._graph_nav_client.set_localization(
            initial_guess_localization=loc,
            ko_tform_body=odom_tform_body.to_proto(),
            max_distance=P.GRAPHNAV_RELOC_MAX_DIST_M,
            max_yaw=P.GRAPHNAV_RELOC_MAX_YAW_RAD,
            fiducial_init=_graph_nav_pb2.SetLocalizationRequest.FIDUCIAL_INIT_NO_FIDUCIAL)
        MISSION_STATS['graphnav_relocalizations'] = MISSION_STATS.get('graphnav_relocalizations', 0) + 1
        ML.localization_localization_re_anchoring_succeeded_away(why, name, d_wp)
        return True
    except ROBOT_ERRORS as e:
        MISSION_STATS['graphnav_relocalization_fail'] = MISSION_STATS.get('graphnav_relocalization_fail', 0) + 1
        ML.localization_localization_re_anchoring_failed(why, e)
        return False


def _distance_from_waypoint(recordingInterface, robot_state_client, waypoint_id, name):
    """(robot distance from the waypoint, 'da GraphNav' or 'dalle pose VISION'), (None, '') if
    unknown. Never raises."""
    try:
        loc = recordingInterface._graph_nav_client.get_localization_state().localization
        if loc.waypoint_id == waypoint_id:
            p = loc.waypoint_tform_body.position
            return float(np.hypot(p.x, p.y)), 'from GraphNav'
        # Localized on another waypoint (for example a breadcrumb at the start, next to
        # wp_0): body pose relative to it, composed with the poses of the two waypoints saved
        # at creation. The drift between the two creations is small if they are close in time,
        # much less than that of the current VISION poses.
        poses = getattr(recordingInterface, 'waypoint_poses', None) or {}
        by_id = {p.get('waypoint_id'): p for p in poses.values() if p.get('waypoint_id')}
        a, b = by_id.get(loc.waypoint_id), by_id.get(waypoint_id)
        if loc.waypoint_id and a is not None and b is not None:
            bx, by = float(loc.waypoint_tform_body.position.x), float(loc.waypoint_tform_body.position.y)
            c, s = np.cos(a['yaw']), np.sin(a['yaw'])
            rx, ry = a['x'] + bx * c - by * s, a['y'] + bx * s + by * c
            return float(np.hypot(rx - b['x'], ry - b['y'])), 'from GraphNav (on a nearby waypoint)'
    except ROBOT_ERRORS:
        pass
    try:
        wp = (getattr(recordingInterface, 'waypoint_poses', None) or {}).get(name)
        if wp is not None:
            rx, ry, _, _ = connection.getPosition(robot_state_client)
            return float(np.hypot(rx - wp['x'], ry - wp['y'])), 'from the VISION poses'
    except ROBOT_ERRORS:
        pass
    return None, ''


def wp_name_by_id(recordingInterface, wp_id):
    for name, p in (getattr(recordingInterface, 'waypoint_poses', None) or {}).items():
        if p.get('waypoint_id') == wp_id:
            return name
    return (wp_id or '?')[:12]
