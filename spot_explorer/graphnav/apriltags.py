"""The starting fiducial (AprilTag): search, end-of-mission drift, correction of the return to wp_0."""
import time
import numpy as np
from bosdyn.client.frame_helpers import VISION_FRAME_NAME, BODY_FRAME_NAME, get_a_tform_b
from bosdyn.client.math_helpers import Quat, SE3Pose
from spot_explorer import config as P
from spot_explorer.robot import connection
from spot_explorer.records import MISSION_CTX, MISSION_STATS
from spot_explorer.graphnav.navigation import graphnav_navigate_to
from spot_explorer.robot.errors import ROBOT_ERRORS, describe
from bosdyn.api import world_object_pb2
from bosdyn.client.world_object import WorldObjectClient
from spot_explorer import missionLog as ML


def find_fiducials(robot, robot_state_client, wait_s=0.0, fiducial_id=None):
    """
    Fiducials (AprilTags) Spot sees right now from any camera, nearest first:
    [{'id', 'xy' (VISION frame), 'dist', 'avanti', 'sinistra' (m, in the body frame),
    'camera'}]. fiducial_id: only that one. Retries for up to wait_s seconds if it sees none.
    Empty list if none, or if the service does not answer (never raises).
    """
    try:
        client = robot.ensure_client(WorldObjectClient.default_service_name)
    except ROBOT_ERRORS as e:
        ML.apriltags_fiducial_world_object_service_available(e)
        return []
    t_end = time.time() + max(0.0, wait_s)
    while True:
        found = []
        try:
            rx, ry, _, q = connection.getPosition(robot_state_client)
            yaw = float(connection.yaw_of(q))
            resp = client.list_world_objects(object_type=[world_object_pb2.WORLD_OBJECT_APRILTAG])
            for o in resp.world_objects:
                tag = o.apriltag_properties
                if fiducial_id is not None and tag.tag_id != int(fiducial_id):
                    continue
                frame = tag.frame_name_fiducial_filtered or tag.frame_name_fiducial
                pose = get_a_tform_b(o.transforms_snapshot, VISION_FRAME_NAME, frame)
                if pose is None:
                    continue
                dx, dy = pose.x - rx, pose.y - ry
                found.append({'id': int(tag.tag_id), 'xy': (float(pose.x), float(pose.y)),
                              'robot_in_tag': _robot_in_tag_frame(o.transforms_snapshot, frame, pose,
                                                                    robot_state_client),
                              'dist': float(np.hypot(dx, dy)),
                              'forward': float(dx * np.cos(yaw) + dy * np.sin(yaw)),
                              'left': float(-dx * np.sin(yaw) + dy * np.cos(yaw)),
                              'camera': tag.frame_name_camera})
        except ROBOT_ERRORS as e:
            ML.apriltags_fiducial_reading_fiducials_failed(e)
            return []
        if found or time.time() >= t_end:
            return sorted(found, key=lambda f: f['dist'])
        time.sleep(0.3)


def _robot_in_tag_frame(snapshot, frame, vision_tform_tag, robot_state_client):
    """Body position in the tag frame (x, y, z), or None. The tag does not move, so this
    position is not affected by odometry drift: compared with the one at the start it
    tells how far the robot really is from the starting point."""
    try:
        tag_tform_body = get_a_tform_b(snapshot, frame, BODY_FRAME_NAME)
        if tag_tform_body is None:
            x, y, z, q = connection.getPosition(robot_state_client)
            vision_tform_body = SE3Pose(x, y, z, Quat(w=q.w, x=q.x, y=q.y, z=q.z))
            tag_tform_body = vision_tform_tag.inverse() * vision_tform_body
        return (float(tag_tform_body.x), float(tag_tform_body.y), float(tag_tform_body.z))
    except ROBOT_ERRORS:
        return None


def _offset_from_start(start, now):
    """Distance (m) between the robot position at the start and now, in the frame of the
    starting tag. Without the tag pose (None), from the VISION positions of the tag relative
    to the robot, which are affected by the odometry rotation."""
    a, b = start.get('robot_in_tag'), now.get('robot_in_tag')
    if a is not None and b is not None:
        return float(np.linalg.norm(np.subtract(a, b)))
    return None


def describe_fiducial(f):
    """One log line for a fiducial from find_fiducials."""
    side = 'in front' if f['forward'] >= 0 else 'behind'
    return (f"tag {f['id']} at {f['dist']:.2f} m, {side} ({f['forward']:+.2f} m forward, "
            f"{f['left']:+.2f} m to the left), camera {f['camera'] or '?'}")


def graphnav_check_start_fiducial(robot, robot_state_client):
    """
    Back on wp_0: does it see the starting fiducial again (MISSION_CTX['start_fiducial'])?
    The tag has not moved, so the shift of its position in the VISION frame is the odometry
    drift accumulated over the whole mission. Measurement and log only.
    """
    start = MISSION_CTX.get('start_fiducial')
    if not start:
        return None
    now = find_fiducials(robot, robot_state_client, wait_s=P.START_FIDUCIAL_WAIT_S,
                         fiducial_id=start['id'])
    if not now:
        ML.apriltags_fiducial_back_wp_starting_tag(start)
        return None
    dx, dy = now[0]['xy'][0] - start['xy'][0], now[0]['xy'][1] - start['xy'][1]
    drift = float(np.hypot(dx, dy))
    MISSION_STATS['start_fiducial_drift_m'] = drift
    ML.apriltags_fiducial_back_wp_see_again(drift, dx, dy, now)
    offset = _offset_from_start(start, now[0])
    if offset is not None:
        ML.apriltags_wp0_according_tag_robot_starting(offset)
    return {'drift': drift, 'offset': offset}


def graphnav_correct_wp0_with_fiducial(robot, recordingInterface, robot_state_client, command_client,
                                       offset):
    """
    Correction of the return to wp_0 (see WP0_FIDUCIAL_CORRECTION). GraphNav says "arrived",
    but the starting tag says the robot is `offset` m from the start: GraphNav localized
    badly (on open ground with few references). GraphNav is
    relocalized on the tag (as at start-up) and the robot goes back to wp_0 again, up to
    WP0_FIDUCIAL_MAX_CORRECTIONS times, until the offset drops below
    WP0_FIDUCIAL_TOLERANCE_M. If the tag is not visible or the relocalization fails, it
    stops where it is. Returns the final offset, or the starting one if nothing was
    corrected. Never raises.
    """
    start = MISSION_CTX.get('start_fiducial')
    MISSION_STATS['wp0_offset_m'] = round(offset, 2)
    MISSION_STATS['wp0_corrections'] = 0
    if not P.WP0_FIDUCIAL_CORRECTION or not start or offset <= P.WP0_FIDUCIAL_TOLERANCE_M:
        MISSION_STATS['wp0_offset_final_m'] = round(offset, 2)
        return offset
    try:
        wp0 = next(w for w in recordingInterface._get_graph(force_refresh=True).waypoints
                   if w.annotations.name == "wp_0")
    except ROBOT_ERRORS + (StopIteration,) as e:
        ML.apriltags_wp0_correction_possible_wp_found(e)
        MISSION_STATS['wp0_offset_final_m'] = round(offset, 2)
        return offset
    for k in range(1, P.WP0_FIDUCIAL_MAX_CORRECTIONS + 1):
        ML.apriltags_wp0_correction_graphnav_says_arrived(k, offset, start)
        try:
            ok = recordingInterface.initialize_with_fiducial(robot_state_client, fiducial_id=start['id'])
        except ROBOT_ERRORS as e:
            ML.apriltags_wp0_relocalization_tag_failed(e)
            ok = False
        if not ok:
            ML.apriltags_wp0_without_relocalization_tag_do()
            break
        arrived = graphnav_navigate_to(recordingInterface, wp0.id, robot_state_client, command_client,
                                       f"correction {k} of the return to wp_0", move='graphnav_correction')
        MISSION_STATS['wp0_corrections'] = k
        now = find_fiducials(robot, robot_state_client, wait_s=P.START_FIDUCIAL_WAIT_S, fiducial_id=start['id'])
        new = _offset_from_start(start, now[0]) if now else None
        if new is None:
            ML.apriltags_wp0_after_correction_tag_longer(k, arrived)
            offset = float('nan')
            break
        ML.apriltags_wp0_after_correction_start_before(k, new, offset, arrived)
        offset = new
        if offset <= P.WP0_FIDUCIAL_TOLERANCE_M:
            break
    MISSION_STATS['wp0_offset_final_m'] = None if not np.isfinite(offset) else round(offset, 2)
    return offset
