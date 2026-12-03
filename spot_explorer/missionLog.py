"""
MISSION LOG: the messages the mission writes, in one place, with the switches to turn
them on and off.

Do not change the text of the lines: tools/live_viewer.py, tests/test_mission.py and
test_replay read it (prefixes such as [EMERGENCY], exact sentences, the [CONFIG] Graph line).

How to use it, in the code:
    from spot_explorer import missionLog as ML
    ML.emergency_map_downloaded()          # one function per message
    ML.log("BATTERY", "any other line")    # generic line, with the same switches

Every line starts with a TAG in square brackets ([CONFIG], [BATTERY], ...). The switches
below decide, tag by tag, whether the line is written (on screen and in mission_log.txt).
"""
# No imports of the project here at the top: almost every module imports this file, and
# config.py imports perception/, so an import of config here would be circular. Every
# function imports what it needs when it is called.


# =========================================================================================
# SWITCHES
# =========================================================================================
# False = the lines with that tag are not written (neither on screen nor in mission_log.txt).
# A tag not listed here is written. OTHER: lines with no [TAG] of their own (blank lines,
# table rows) outside a tagged block; inside a block they follow the tag of the line above.
LOG_ENABLED = {
    'ALMOST': True,
    'ANCHORING': True,
    'ARRIVAL': True,
    'ATTEMPT': True,
    'BACKOFF': True,
    'BATTERY': True,
    'BLOCK': True,
    'BLOCKED': True,
    'BREADCRUMB': True,
    'CELL': True,
    'CELL FRONTIER': True,
    'CELL RULES': True,
    'CLOSURE': True,
    'CONE': True,
    'CONFIG': True,
    'COVERAGE': True,
    'CRUISE': True,
    'CRUISE-DIAG': True,
    'DATA SAVE': True,
    'DEFER': True,
    'DETOUR': True,
    'DRIFT': True,
    'EARLY': True,
    'EDGES': True,
    'END': True,
    'ERROR': True,
    'ESTOP': True,
    'FAIL': True,
    'FIDUCIAL': True,
    'FIDUCIAL INIT': True,
    'FINAL SCAN': True,
    'FINAL STEP': True,
    'FRONTIER': True,
    'FRONTIER_RANK': True,
    'GAIT': True,
    'GOAL': True,
    'GRAPH': True,
    'GRAPH DISCONNECTED': True,
    'GRAPHNAV': True,
    'GRID': True,
    'GROUND-FILTER': True,
    'HEIGHTS': True,
    'INFO': True,
    'LOCALIZATION': True,
    'LOCALIZATION STATE': True,
    'LOG': True,
    'LOOPS': True,
    'LOW-OBSTACLES': True,
    'MAP': True,
    'MAP DOWNLOAD': True,
    'MOVE': True,
    'MULTINODE': True,
    'NEAR-LIMIT': True,
    'NEAREST_WP': True,
    'NO PATH': True,
    'NODE': True,
    'NODES': True,
    'OK': True,
    'OTHER': True,   # lines with no tag of their own, outside a tagged block
    'PARTIAL STEP': True,
    'PATH': True,
    'PHOTO': True,
    'PLAN': True,
    'PLANNING': True,
    'PRECHECK': True,
    'PROGRESS': True,
    'RECORDING': True,
    'RECOVERY': True,
    'RECOVERY ERROR': True,
    'REFRESH': True,
    'REPLAN': True,
    'REPLAN FAILED': True,
    'REPLAN STABLE': True,
    'RETREAT': True,
    'RETURN': True,
    'ROBOT': True,
    'ROTATION': True,
    'SEEN': True,
    'SERPENTINE': True,
    'SHORTCUT': True,
    'SIDE': True,
    'SIM': True,
    'SKIP': True,
    'SKIP-ROUND': True,
    'SLOPES': True,
    'SPACE': True,
    'STALL': True,
    'STOP': True,
    'TARGET': True,
    'TIMING': True,
    'TRAVEL': True,
    'VISITED': True,
    'WARNING': True,
    'WAYPOINT': True,
    'WAYPOINTS': True,
    'WP0': True,
}

# Always written, whatever LOG_ENABLED says: they tell the operator what to do with the robot.
ALWAYS_ON = {'EMERGENCY', 'FALL'}


def enabled(tag):
    """True if the lines with this tag are written."""
    return tag in ALWAYS_ON or LOG_ENABLED.get(tag, True)


def log(tag, msg, newline_before=False):
    """Write '[TAG] msg' if the tag is on. newline_before: an empty line before it."""
    if enabled(tag):
        print(("\n" if newline_before else "") + f"[{tag}] {msg}")


# =========================================================================================
# CONFIGURATION (top of the log)
# =========================================================================================

def print_configuration():
    """Switches and thresholds at the top of the log, so it can be read knowing which values
    produced it."""
    if not enabled('CONFIG'):
        return
    # Imported here and not at the top: summary imports half of the mission, and this file
    # must stay importable from anywhere without import cycles.
    from spot_explorer import config as P
    from spot_explorer.mission import summary
    from spot_explorer.perception import gait, geometry, slopes, spot_grid
    from spot_explorer.planning import roadmap, safe_frontier
    print("[CONFIG] SWITCHES: " + "  ".join(
        f"{k.split('.')[-1]}={v}" for k, v in summary.mission_switches().items()))
    print(f"[CONFIG] SLOPE_THRESHOLD={slopes.SLOPE_THRESHOLD}  "
          f"LATERAL_SLOPE_COST_MULTIPLIER={slopes.LATERAL_SLOPE_COST_MULTIPLIER}  "
          f"OBSTACLE_THRESHOLD={geometry.OBSTACLE_THRESHOLD}  ROUGH_THRESHOLD={spot_grid.ROUGH_THRESHOLD}  "
          f"NEAR_THRESHOLD_MARGIN_FRACTION={slopes.NEAR_THRESHOLD_MARGIN_FRACTION}")
    print(f"[CONFIG] EDGE PROFILE: base={slopes.SLOPE_BASELINE_M}m  "
          f"lateral_slice=+/-{slopes.LATERAL_SLICE_HALF_WIDTH_M}m  "
          f"min_coverage={slopes.MIN_ARC_SAMPLE_FRACTION:.0%}")
    plain_max, moderate_max = gait.slope_thresholds()
    print(f"[CONFIG] GAIT: plain<{plain_max}/{gait.GAIT_PLAIN_ROUGH_MAX}  "
          f"moderate<{moderate_max}/{gait.GAIT_MODERATE_ROUGH_MAX}  "
          f"mu={gait.GAIT_MU_PLAIN}/{gait.GAIT_MU_MODERATE}/{gait.GAIT_MU_HARD}")
    print(f"[CONFIG] TERRAIN: terrain_valid >= {spot_grid.TERRAIN_VALID_MIN} "
          f"(was > 0.0, depended on the sign of a numerical residue)  "
          f"cells never written: plateau >= {spot_grid.UNWRITTEN_MIN_CELLS} cells, "
          f"at least {spot_grid.UNWRITTEN_MIN_SPOT_INVALID:.0%} marked invalid by Spot")
    print(f"[CONFIG] ROTATION: prefilter {geometry.ROTATION_CLEARANCE_M:.3f} m "
          f"(air {geometry.ROTATION_CLEARANCE_AIR_M:.2f} m, separate from the "
          f"{geometry.ROBOT_CLEARANCE_AIR_M:.2f} m of the advance), then check on the "
          f"swept sector in steps of {geometry.ROTATION_SWEEP_STEP_DEG:.0f} deg "
          f"(tolerance {geometry.ROTATION_NOISE_TOLERANCE_M:.2f} m on the noise); "
          f"SIDEWAYS WALKING DISABLED")
    print(f"[CONFIG] RETURNS: GraphNav breadcrumb every "
          f"{P.GRAPHNAV_WAYPOINT_MIN_SPACING_M:.2f} m; walked retreat after a fall. PRM nodes discarded below "
          f"{P.PRM_NODE_MIN_CLEARANCE_M:.2f} m of free space, only where seen. "
          f"Exemption of {roadmap.STOP_NODE_MAP_IGNORE_M:.2f} m from the global map "
          f"around the robot: now only after a fall")
    print(f"[CONFIG] OBSTACLES: median over {safe_frontier.OBSTACLE_MEDIAN_FRAMES} scans "
          f"+ hysteresis {safe_frontier.OBSTACLE_HYSTERESIS_M:.2f} m around "
          f"{geometry.FRONTIER_CLEARANCE_M:.2f} m (measured noise 1.5 cm typical, 7.3 peak); "
          f"obstacle cells excluded from the edge slope sampling")
    print(f"[CONFIG] BATTERY: return to wp_0 below {P.BATTERY_RETURN_PCT:.0f}% "
          f"({P.BATTERY_RETURN_CONFIRM} readings in a row; 0 = off), reading at most every "
          f"{P.BATTERY_SAMPLE_S:.0f} s, data in battery.csv")
    print(f"[CONFIG] GOAL: arrival tolerance {P.GOAL_REACHED_TOLERANCE_M:.2f} m "
          f"(= half body + frontier margin), point chosen again up to "
          f"{P.MAX_BLOCK_REPLANS} times if it turns out unreachable")
    print(f"[CONFIG] GOAL CHOICE: only points reachable from the robot in the graph (if there "
          f"are any), preferred free space {P.TARGET_CLEARANCE_M:.2f} m (minimum "
          f"{geometry.PLAN_CLEARANCE_M:.2f}), at least {P.TARGET_CELL_BORDER_M:.2f} m from the border "
          f"of the cell, goals refused by the frontier excluded for the mission; arrival "
          f"valid even with the robot outside the cell up to {P.ARRIVAL_OUTSIDE_CELL_M:.2f} m")


def grid_env_invalid(env_grid, rows, cols, cell):
    """SPOT_MISSION_GRID cannot be read: the values in use are these."""
    log('CONFIG', f"SPOT_MISSION_GRID='{env_grid}' not valid (expected 'rows,cols,side'): "
                  f"using {rows},{cols},{cell:g}.")


def mission_grid(rows, cols, cell, source):
    """Size of the mission grid and where it comes from."""
    log('CONFIG', f"Mission grid: {rows} x {cols} cells of {cell:.1f} m "
                  f"({rows * cell:.0f} m x {cols * cell:.0f} m; source: {source})")


def mission_start_cell(r0, c0, name, ahead, behind, left, right, source):
    """Starting cell and extent of the grid around the robot."""
    log('CONFIG', f"Start: cell ({r0},{c0}){' ' + name if name else ''}; from the robot the grid "
                  f"goes {ahead:.1f} m ahead, {behind:.1f} m behind, {left:.1f} m to the left, "
                  f"{right:.1f} m to the right (source: {source})")


def mission_lattice_and_graph():
    """Lattice and graph of the mission (the test_replay reads the Graph line)."""
    from spot_explorer import config as P
    log('CONFIG', f"Lattice: requested spacing "
                  f"{'suggested' if P.MISSION_LATTICE_SPACING_M is None else '%.3f m' % P.MISSION_LATTICE_SPACING_M}, "
                  f"rings {P.MISSION_LATTICE_RINGS if P.MISSION_LATTICE_RINGS is not None else 'all'}")
    # test_replay reads method and edges from this line; distribution, density and seed from
    # the [GRAPH] Random nodes line, written when the graph is built.
    log('CONFIG', f"Graph: nodes {P.MISSION_GRAPH_SAMPLING}"
                  + (f" ({P.MISSION_RANDOM_DISTRIBUTION}, {P.MISSION_RANDOM_DENSITY:g} nodes/m2, seed "
                     f"{'random' if P.MISSION_RANDOM_SEED is None else P.MISSION_RANDOM_SEED})"
                     if P.MISSION_GRAPH_SAMPLING == 'random' else "")
                  + f"; edges from {P.PRM_MIN_EDGE_M:g} to {P.PRM_MAX_EDGE_M:g} m")


# =========================================================================================
# START-UP
# =========================================================================================

def log_folders(log_folder, data_folder):
    log('LOG', f"Log folder: {log_folder}  |  data and images: {data_folder}")


def starting_fiducial(fiducials, description):
    """fiducials: the list from apriltags.find_fiducials (not empty); description: the text of
    apriltags.describe_fiducial for the first one."""
    log('FIDUCIAL', f"Starting fiducial: {description}"
                    + (f"; I see {len(fiducials) - 1} more: "
                       + ", ".join(str(f['id']) for f in fiducials[1:]) if len(fiducials) > 1 else ""))


def no_starting_fiducial():
    from spot_explorer import config as P
    log('FIDUCIAL', f"No fiducial "
                    f"{'' if P.START_FIDUCIAL_ID is None else f'with ID {P.START_FIDUCIAL_ID} '}"
                    f"seen in {P.START_FIDUCIAL_WAIT_S:.0f} s by any camera: starting without. "
                    f"Spot only recognizes AprilTag 36h11 (the Boston Dynamics fiducials).")


# =========================================================================================
# END OF THE MISSION
# =========================================================================================

def battery_low_closure():
    log('BATTERY', "Mission closed before finishing the exploration: the closure is "
                   "the normal one (final scan, summary, return to wp_0, map downloaded).")


def wp0_return_failed():
    log('GRAPHNAV', "Return to wp_0 failed: the robot sits down where it is.")


def wp0_return_battery(pct_start, pct_end, seconds):
    log('BATTERY', f"Return to wp_0: from {pct_start:.0f}% to {pct_end:.0f}% "
                   f"({pct_start - pct_end:.1f} points in {seconds:.0f} s)")


def closure_timing(times):
    """times: {phase: seconds} of the closure, printed from the longest."""
    if not enabled('TIMING'):
        return
    print(f"[TIMING] Mission closure, {sum(times.values()):.1f} s in all:")
    for k, v in sorted(times.items(), key=lambda kv: -kv[1]):
        print(f"  {k:32s} {v:6.1f} s")


# =========================================================================================
# EMERGENCY (always written)
# =========================================================================================

def emergency_start(exc, fallen):
    log('EMERGENCY', f"Mission interrupted ({type(exc).__name__}): "
                     + ("the robot is on the ground, " if fallen else "I stop the robot, sit it down, ")
                     + "I save the GraphNav map.", newline_before=True)


def emergency_frontier_not_cleared(exc):
    log('EMERGENCY', f"Frontier thread not cleared ({exc!r}).")


def emergency_sit_failed(exc):
    log('EMERGENCY', f"I could not sit the robot down ({exc!r}): use the tablet.")


def emergency_powered_off():
    log('EMERGENCY', "Robot sitting and motors off.")


def emergency_recording_not_stopped(exc):
    log('EMERGENCY', f"GraphNav recording not stopped ({exc!r}).")


def emergency_maps_not_saved(exc):
    log('EMERGENCY', f"Global maps not saved ({exc!r}).")


def emergency_map_downloaded():
    log('EMERGENCY', "GraphNav map downloaded.")


def emergency_map_not_downloaded(exc):
    log('EMERGENCY', f"GraphNav map not downloaded ({exc!r}).")


def fall(exc):
    """The robot has fallen: the box with what the operator has to do."""
    print("\n" + "=" * 70)
    log('FALL', f"MISSION INTERRUPTED: {exc}")
    log('FALL', "The robot is on the ground and has NOT tried to go back to base.")
    log('FALL', "Take control from the tablet, check the robot, then stand it up by hand.")
    print("=" * 70)


def mission_exception(exc, traceback_text):
    """Mission ended with an exception: the line and the traceback, written even with LOG
    off (they are needed to understand what happened)."""
    print(f"[LOG] The mission ended with an exception: {exc!r}")
    print(traceback_text)


# =========================================================================================
# graphnav/apriltags.py 
# =========================================================================================

def apriltags_fiducial_world_object_service_available(e):
    if enabled('FIDUCIAL'):
        from spot_explorer.robot.errors import describe
        print(f"[FIDUCIAL] World-object service not available: {describe(e)}")


def apriltags_fiducial_reading_fiducials_failed(e):
    if enabled('FIDUCIAL'):
        from spot_explorer.robot.errors import describe
        print(f"[FIDUCIAL] Reading the fiducials failed: {describe(e)}")


def apriltags_fiducial_back_wp_starting_tag(start):
    if enabled('FIDUCIAL'):
        print(f"[FIDUCIAL] Back on wp_0 the starting tag {start['id']} is not visible: "
              f"no end-of-mission drift measurement.")


def apriltags_fiducial_back_wp_see_again(drift, dx, dy, now):
    if enabled('FIDUCIAL'):
        from spot_explorer.graphnav.apriltags import describe_fiducial
        print(f"[FIDUCIAL] Back on wp_0 I see again {describe_fiducial(now[0])}. In the "
              f"VISION frame it moved by {drift:.2f} m (dx {dx:+.2f}, dy {dy:+.2f}) since "
              f"I saw it at the start: it is the odometry drift of the whole mission.")


def apriltags_wp0_according_tag_robot_starting(offset):
    if enabled('WP0'):
        print(f"[WP0] According to the tag the robot is {offset:.2f} m from the starting point.")


def apriltags_wp0_correction_possible_wp_found(e):
    if enabled('WP0'):
        from spot_explorer.robot.errors import describe
        print(f"[WP0] Correction not possible: wp_0 not found ({describe(e)}).")


def apriltags_wp0_correction_graphnav_says_arrived(k, offset, start):
    if enabled('WP0'):
        from spot_explorer import config as P
        print(f"[WP0] CORRECTION {k}/{P.WP0_FIDUCIAL_MAX_CORRECTIONS}: GraphNav says arrived, but "
              f"according to tag {start['id']} the robot is {offset:.2f} m from the start (beyond "
              f"{P.WP0_FIDUCIAL_TOLERANCE_M:.2f} m). I relocalize GraphNav on the tag and go back to wp_0.")


def apriltags_wp0_relocalization_tag_failed(e):
    if enabled('WP0'):
        from spot_explorer.robot.errors import describe
        print(f"[WP0] Relocalization on the tag failed ({describe(e)}).")


def apriltags_wp0_without_relocalization_tag_do():
    if enabled('WP0'):
        print("[WP0] Without relocalization on the tag I do not correct: I stay where I am.")


def apriltags_wp0_after_correction_tag_longer(k, arrived):
    if enabled('WP0'):
        print(f"[WP0] After correction {k} the tag is no longer visible (GraphNav: "
              f"{'arrived' if arrived else 'not arrived'}): I do not know how far I am.")


def apriltags_wp0_after_correction_start_before(k, new, offset, arrived):
    if enabled('WP0'):
        print(f"[WP0] After correction {k}: {new:.2f} m from the start (before {offset:.2f} m), "
              f"GraphNav {'arrived' if arrived else 'NOT arrived'}.")


# =========================================================================================
# graphnav/localization.py 
# =========================================================================================

def localization_drift_localized_automatic_spot_waypoint(where):
    if enabled('DRIFT'):
        print(f"[DRIFT] {where}: localized on an automatic Spot waypoint (or not localized): "
              f"drift not measurable here.")


def localization_drift_localized_created_min_ago(where, name, d, dx, dy, age):
    if enabled('DRIFT'):
        print(f"[DRIFT] {where}: localized on {name}, created {age / 60:.1f} min ago -> the odometry "
              f"(VISION) is off by {d:.2f} m (dx {dx:+.2f}, dy {dy:+.2f}) from where GraphNav "
              f"puts the robot.")


def localization_drift_measurement_failed(where, e):
    if enabled('DRIFT'):
        from spot_explorer.robot.errors import describe
        print(f"[DRIFT] {describe(where)}: measurement failed ({type(e).__name__}: {describe(e)}).")


def localization_localization_state_readable_error(where, loc):
    if enabled('LOCALIZATION'):
        print(f"[LOCALIZATION] {where}: state not readable ({loc['error']}).")


def localization_localization_last_step_last_tier(where, loc_state, det, pitch):
    if enabled('LOCALIZATION'):
        from spot_explorer.records import MISSION_STATS
        print(f"[LOCALIZATION] {where}: {loc_state} | {det} | last step {MISSION_STATS.get('last_tier')}, "
              f"pitch {pitch:.1f} deg.")


def localization_localization_re_anchoring_waypoint_ours(why):
    if enabled('LOCALIZATION'):
        print(f"[LOCALIZATION] Re-anchoring {why}: no waypoint of ours known.")


def localization_localization_re_anchoring_nearest_waypoint(why, name, d_wp):
    if enabled('LOCALIZATION'):
        print(f"[LOCALIZATION] Re-anchoring {why}: the nearest waypoint ({name}) is "
              f"{d_wp:.1f} m away, too far.")


def localization_localization_re_anchoring_graph(why, name):
    if enabled('LOCALIZATION'):
        print(f"[LOCALIZATION] Re-anchoring {why}: {name} is not in the graph.")


def localization_localization_re_anchoring_succeeded_away(why, name, d_wp):
    if enabled('LOCALIZATION'):
        print(f"[LOCALIZATION] Re-anchoring {why}: succeeded on {name} ({d_wp:.2f} m away according to "
              f"our poses; guess from odometry, refined by ICP).")


def localization_localization_re_anchoring_failed(why, e):
    if enabled('LOCALIZATION'):
        from spot_explorer.robot.errors import describe
        print(f"[LOCALIZATION] Re-anchoring {describe(why)}: failed ({describe(e)}).")


# =========================================================================================
# graphnav/map_recording.py 
# =========================================================================================

def map_recording_line():
    if enabled('OTHER'):
        print(f"\n[{'=' * 40}]")


def map_recording_anchoring_starting_global_anchoring_optimizati():
    if enabled('ANCHORING'):
        print(f"[ANCHORING] Starting global anchoring optimization...")


def map_recording_anchoring_optimization_completed():
    if enabled('ANCHORING'):
        print(f"[ANCHORING] ✓ Optimization completed!")


def map_recording_anchoring_status_iterations_final_cost(response):
    if enabled('ANCHORING'):
        print(
            f"[ANCHORING] Status: {response.status}, Iterations: {response.iteration}, Final cost: {response.cost:.4f}")


def map_recording_anchoring_line():
    if enabled('ANCHORING'):
        print(f"[{'=' * 40}]\n")


def map_recording_anchoring_optimization_failed(e):
    if enabled('ANCHORING'):
        from spot_explorer.robot.errors import describe
        print(f"[ANCHORING] ✗ Optimization failed: {describe(e)}")


def map_recording_loops_created_new_edges(response):
    if enabled('LOOPS'):
        print(f'[LOOPS] Created {len(response.new_subgraph.edges)} new edges.')


def map_recording_info_folder_download_graph(filepath):
    if enabled('INFO'):
        print(f"[INFO] Folder to download the graph to: {filepath}")


def map_recording_map_download_new_map_will_go(unique_folder):
    if enabled('MAP DOWNLOAD'):
        print(f"[MAP DOWNLOAD] The new map will go to: {unique_folder}")


def map_recording_fiducial_init_initialization_fiducial():
    if enabled('FIDUCIAL INIT'):
        print(f"[FIDUCIAL INIT] Initialization with the FIDUCIAL...")


def map_recording_fiducial_init_robot_state_readable(e):
    if enabled('FIDUCIAL INIT'):
        from spot_explorer.robot.errors import describe
        print(f"[FIDUCIAL INIT] ✗ Robot state not readable: {describe(e)}")


def map_recording_fiducial_init_fiducial_searched_id(fiducial_id):
    if enabled('FIDUCIAL INIT'):
        print(f"[FIDUCIAL INIT] Fiducial searched: ID {fiducial_id}")


def map_recording_fiducial_init_fiducial_searched_nearest_any():
    if enabled('FIDUCIAL INIT'):
        print(f"[FIDUCIAL INIT] Fiducial searched: the nearest (any ID)")


def map_recording_fiducial_init_succeeded_robot_localized_fiduci():
    if enabled('FIDUCIAL INIT'):
        print(f"[FIDUCIAL INIT] ✓ SUCCEEDED: robot localized on the fiducial, which stays in the map.")


def map_recording_fiducial_init_failed(e):
    if enabled('FIDUCIAL INIT'):
        from spot_explorer.robot.errors import describe
        print(f"[FIDUCIAL INIT] ✗ FAILED: {describe(e)}")


def map_recording_fiducial_init_possible_causes():
    if enabled('FIDUCIAL INIT'):
        print(f"[FIDUCIAL INIT] Possible causes:")


def map_recording_fiducial_init_fiducial_any_visible(fiducial_id):
    if enabled('FIDUCIAL INIT'):
        print(f"  1. Fiducial {fiducial_id if fiducial_id else '(any)'} is not visible")


def map_recording_fiducial_init_robot_too_far_fiducial():
    if enabled('FIDUCIAL INIT'):
        print(f"  2. The robot is too far from the fiducial (better within 1-2 m)")


def map_recording_fiducial_init_fiducial_snapshot_wp_was():
    if enabled('FIDUCIAL INIT'):
        print(f"  3. The fiducial is not in the snapshot of wp_0 (it was not in view when it was created)")


def map_recording_fiducial_init_enough_light():
    if enabled('FIDUCIAL INIT'):
        print(f"  4. Not enough light")


def map_recording_fiducial_init_carrying_without_localization_fi():
    if enabled('FIDUCIAL INIT'):
        print(f"[FIDUCIAL INIT] Carrying on without localization on the fiducial.")


def map_recording_localization_state_robot_localized():
    if enabled('LOCALIZATION STATE'):
        print(f"\n[LOCALIZATION STATE] ✓ Robot LOCALIZED")


def map_recording_localization_state_waypoint_id(waypoint_id):
    if enabled('LOCALIZATION STATE'):
        print(f"  Waypoint ID: {waypoint_id}")


def map_recording_localization_state_waypoint_name(waypoint_name):
    if enabled('LOCALIZATION STATE'):
        print(f"  Waypoint name: {waypoint_name}")


def map_recording_localization_state_position_relative_waypoint(pos):
    if enabled('LOCALIZATION STATE'):
        print(f"  Position relative to the waypoint: ({pos.x:.3f}, {pos.y:.3f}, {pos.z:.3f})")


def map_recording_localization_state_robot_localized_2():
    if enabled('LOCALIZATION STATE'):
        print(f"\n[LOCALIZATION STATE] ✗ Robot NOT LOCALIZED")


def map_recording_localization_state_waypoint_id_localization_st():
    if enabled('LOCALIZATION STATE'):
        print(f"  No waypoint_id in the localization state")


def map_recording_localization_state_localization_state_readable(e):
    if enabled('LOCALIZATION STATE'):
        from spot_explorer.robot.errors import describe
        print(f"\n[LOCALIZATION STATE] ✗ Localization state not readable: {describe(e)}")


def map_recording_waypoint_created_yaw_deg_cell(new_name, x, y, yaw, cell_row, cell_col):
    if enabled('WAYPOINT'):
        import numpy as np
        print(f"[WAYPOINT] {new_name} created at ({x:.2f}, {y:.2f}), yaw {np.degrees(yaw):.0f} deg"
              + (f", cell ({cell_row},{cell_col})" if cell_row is not None and cell_col is not None else "")
              + ".")


def map_recording_waypoint_created_status(new_name, resp):
    if enabled('WAYPOINT'):
        print(f"[WAYPOINT] {new_name} NOT created (status {resp.status}).")


def map_recording_graphnav_right_state_record():
    if enabled('OTHER'):
        print(
            'GraphNav is not in the right state to record: '
            'clear the map (clear_map) or localize the robot on the map '
            '(for example with graph_nav_command_line).'
        )


def map_recording_recording_map_recording_started():
    if enabled('RECORDING'):
        print('[RECORDING] Map recording started.')


def map_recording_recording_starting_recording_failed(err):
    if enabled('RECORDING'):
        from spot_explorer.robot.errors import describe
        print(f'[RECORDING] Starting the recording failed: {describe(err)}')


def map_recording_recording_map_recording_stopped():
    if enabled('RECORDING'):
        print('[RECORDING] Map recording stopped.')


def map_recording_recording_waiting_map_finish_processing():
    if enabled('RECORDING'):
        print('[RECORDING] Waiting for the map to finish processing...')


def map_recording_recording_stopping_recording_failed(err):
    if enabled('RECORDING'):
        from spot_explorer.robot.errors import describe
        print(f'[RECORDING] Stopping the recording failed: {describe(err)}')


def map_recording_map_download_graph_downloaded():
    if enabled('MAP DOWNLOAD'):
        print('[MAP DOWNLOAD] ✗ Graph not downloaded.')


def map_recording_map_download_downloading():
    if enabled('MAP DOWNLOAD'):
        print(f'\n[MAP DOWNLOAD] Downloading...')


def map_recording_map_download_destination(unique_path):
    if enabled('MAP DOWNLOAD'):
        import os
        print(f'[MAP DOWNLOAD] Destination: {os.path.basename(unique_path)}')


def map_recording_map_download_graph_downloaded_waypoints_edges(graph):
    if enabled('MAP DOWNLOAD'):
        print(f'[MAP DOWNLOAD] Graph downloaded: {len(graph.waypoints)} waypoints and {len(graph.edges)} edges')


def map_recording_map_download_map_saved(unique_path):
    if enabled('MAP DOWNLOAD'):
        print(f'[MAP DOWNLOAD] ✓ Map saved in: {unique_path}')


def map_recording_map_download_waypoint_snapshot_downloaded(waypoint):
    if enabled('MAP DOWNLOAD'):
        print(f'[MAP DOWNLOAD] Waypoint snapshot not downloaded: {waypoint.snapshot_id}')


def map_recording_map_download_waypoint_snapshots(num_waypoint_snapshots_downloaded, waypoints):
    if enabled('MAP DOWNLOAD'):
        print(f'[MAP DOWNLOAD] Waypoint snapshots: {num_waypoint_snapshots_downloaded} of {len(waypoints)}.')


def map_recording_map_download_edge_snapshot_downloaded(edge):
    if enabled('MAP DOWNLOAD'):
        print(f'[MAP DOWNLOAD] Edge snapshot not downloaded: {edge.snapshot_id}')


def map_recording_map_download_edge_snapshots(num_edge_snapshots_downloaded, num_to_download):
    if enabled('MAP DOWNLOAD'):
        print(f'[MAP DOWNLOAD] Edge snapshots: {num_edge_snapshots_downloaded} of {num_to_download}.')


def map_recording_waypoints_manual_waypoints_their_cell(waypoints_by_cell):
    if enabled('WAYPOINTS'):
        print(f"[WAYPOINTS] {len(waypoints_by_cell)} manual waypoints with their cell")


def map_recording_breadcrumb_position_readable(e):
    if enabled('BREADCRUMB'):
        from spot_explorer.robot.errors import describe
        print(f"[BREADCRUMB] Position not readable: {describe(e)}")


def map_recording_breadcrumb_waypoint_created(e):
    if enabled('BREADCRUMB'):
        from spot_explorer.robot.errors import describe
        print(f"[BREADCRUMB] Waypoint not created: {describe(e)}")


def map_recording_breadcrumb_waypoint_created_but_localized():
    if enabled('BREADCRUMB'):
        print("[BREADCRUMB] Waypoint created but not localized: I do not put it in the trail "
              "(a waypoint without an id cannot be reached).")


def map_recording_breadcrumb_waypoint_prm_node_trail(wp_name, x, y, prm_node_id, trail):
    if enabled('BREADCRUMB'):
        print(f"[BREADCRUMB] Waypoint {wp_name} at ({x:.2f}, {y:.2f}), PRM node {prm_node_id} "
              f"(trail: {len(trail)} waypoints).")


# =========================================================================================
# graphnav/map_shortcuts.py 
# =========================================================================================

def map_shortcuts_graphnav_shortcut_rejected(e, recordingInterface, a, b):
    if enabled('GRAPHNAV'):
        from spot_explorer.robot.errors import describe
        from spot_explorer.graphnav.localization import wp_name_by_id
        print(f"[GRAPHNAV] Shortcut {wp_name_by_id(recordingInterface, a)}-"
              f"{wp_name_by_id(recordingInterface, b)} rejected ({describe(e)}).")


def map_shortcuts_graphnav_path_shortcuts_up_seen(label, before, after, recordingInterface, target_wp_id, used):
    if enabled('GRAPHNAV'):
        from spot_explorer.graphnav.localization import wp_name_by_id
        from spot_explorer import config as P
        print(f"[GRAPHNAV] {label}: path to {wp_name_by_id(recordingInterface, target_wp_id)} "
              f"{before:.1f} m -> {after:.1f} m with {len(used)} shortcuts "
              f"(up to {P.GRAPHNAV_SHORTCUT_MAX_M:.1f} m, seen free with "
              f"{P.GRAPHNAV_SHORTCUT_MARGIN_M:.2f} m of margin).")


def map_shortcuts_graphnav_shortcuts_map_added(e):
    if enabled('GRAPHNAV'):
        from spot_explorer.robot.errors import describe
        print(f"[GRAPHNAV] Shortcuts from the map not added ({describe(e)}).")


def map_shortcuts_graphnav_spot_loop_closure_attempt(retry, what, attempt, dt, e, write_on_spot):
    if enabled('GRAPHNAV'):
        print(f"[GRAPHNAV] Spot loop closure ({what}): attempt {attempt} failed "
              f"after {dt:.1f} s ({type(e).__name__}: {e})"
              + (("; retrying with Spot writing them itself." if write_on_spot else "; retrying.")
                 if retry else "; carrying on without."))


def map_shortcuts_graphnav_spot_loop_closure_edges(what, n_sdk, dt_all, budget, attempt, timed_out):
    if enabled('GRAPHNAV'):
        print(f"[GRAPHNAV] Spot loop closure ({what}): {n_sdk} edges in {dt_all:.1f} s "
              f"(limit {budget:.0f} s, "
              f"{'TIMED OUT: partial result' if timed_out else 'finished'}"
              + (f", {attempt} attempts" if attempt > 1 else "") + ").")


def map_shortcuts_graphnav_shortcuts_global_map_spot(label, added, n_sdk):
    if enabled('GRAPHNAV'):
        print(f"[GRAPHNAV] {label}: {added} shortcuts from the global map + {n_sdk} from Spot "
              f"(loop closures with collision check).")


# =========================================================================================
# graphnav/navigation.py 
# =========================================================================================

def navigation_graphnav_arrival_facing_yaw_deg(label, face_xy, want, rel):
    if enabled('GRAPHNAV'):
        import numpy as np
        print(f"[GRAPHNAV] {label}: arrival facing ({face_xy[0]:.2f}, {face_xy[1]:.2f}), "
              f"yaw {np.degrees(want):.0f} deg ({np.degrees(rel):+.0f} relative to the waypoint).")


def navigation_graphnav_arrival_heading_computed_using(label, e):
    if enabled('GRAPHNAV'):
        from spot_explorer.robot.errors import describe
        print(f"[GRAPHNAV] {describe(label)}: arrival heading not computed ({describe(e)}): using the waypoint's.")


def navigation_graphnav_start_most(label, timeout_s):
    if enabled('GRAPHNAV'):
        from spot_explorer import config as P
        print(f"[GRAPHNAV] {label}: start (at most {timeout_s:.0f} s, {P.GRAPHNAV_MAX_LINEAR_VEL_MPS:.1f} m/s).")


def navigation_graphnav_graphnav_says_robot_lost(label, relocs):
    if enabled('GRAPHNAV'):
        from spot_explorer import config as P
        print(f"[GRAPHNAV] {label}: GraphNav says the robot is lost: re-anchoring "
              f"({relocs}/{P.GRAPHNAV_MAX_RELOCALIZATIONS}).")


def navigation_graphnav_command_rejected(label, nav_errors, e):
    if enabled('GRAPHNAV'):
        print(f"[GRAPHNAV] {label}: command rejected ({nav_errors}/3): {e}")


def navigation_graphnav_feedback_error(label, fb_errors, e):
    if enabled('GRAPHNAV'):
        from spot_explorer.robot.errors import describe
        print(f"[GRAPHNAV] {describe(label)}: feedback error ({describe(fb_errors)}/3): {describe(e)}")


def navigation_graphnav_arrived(label, t0):
    if enabled('GRAPHNAV'):
        import time
        print(f"[GRAPHNAV] {label}: arrived in {time.time() - t0:.0f} s.")


def navigation_graphnav_graphnav_lost_localization_way(label, relocs):
    if enabled('GRAPHNAV'):
        from spot_explorer import config as P
        print(f"[GRAPHNAV] {label}: GraphNav lost the localization on the way: "
              f"re-anchoring ({relocs}/{P.GRAPHNAV_MAX_RELOCALIZATIONS}).")


def navigation_graphnav_graphnav_lost_localization_stopping(label):
    if enabled('GRAPHNAV'):
        print(f"[GRAPHNAV] {label}: GraphNav lost the localization. Stopping the robot.")


def navigation_graphnav_interrupted(label, status, details, fb):
    if enabled('GRAPHNAV'):
        from spot_explorer.graphnav.navigation import _GRAPHNAV_FAIL_STATUSES
        print(f"[GRAPHNAV] {label}: interrupted -- {_GRAPHNAV_FAIL_STATUSES[status]} "
              f"(reason {details[2]}, route {details[0]}, blockage {details[1]}, "
              f"{getattr(fb, 'remaining_route_length', 0.0):.1f} m to go).")


def navigation_graphnav_time_limit_exceeded_stopping(label, timeout_s):
    if enabled('GRAPHNAV'):
        print(f"[GRAPHNAV] {label}: time limit of {timeout_s:.0f} s exceeded. Stopping the robot.")


def navigation_graphnav_return_wp_graph_available(e):
    if enabled('GRAPHNAV'):
        from spot_explorer.robot.errors import describe
        print(f"[GRAPHNAV] Return to wp_0: graph not available ({describe(e)}).")


def navigation_graphnav_return_wp_waypoint_wp():
    if enabled('GRAPHNAV'):
        print("[GRAPHNAV] Return to wp_0: waypoint wp_0 not found in the graph.")


def navigation_graphnav_return_wp_successful_but(d, why, how):
    if enabled('GRAPHNAV'):
        print(f"[GRAPHNAV] Return to wp_0 NOT successful but near: stopped {d:.2f} m from wp_0 "
              f"(reason: {why}; distance {how}). Measuring fiducial and drift anyway.")


def navigation_graphnav_return_wp_successful_stopped(why, d):
    if enabled('GRAPHNAV'):
        print(f"[GRAPHNAV] Return to wp_0 NOT successful: stopped "
              + (f"{d:.2f} m from wp_0" if d is not None else "at an unknown distance from wp_0")
              + f" (reason: {why}).")


def navigation_graphnav_route_blocked(label, details, t0, fb):
    if enabled('GRAPHNAV'):
        import time
        print(f"[GRAPHNAV] {label}: route {details[0]}, blockage {details[1]} "
              f"after {time.time() - t0:.0f} s, {getattr(fb, 'remaining_route_length', 0.0):.1f} m to go.")


# =========================================================================================
# mission/attempt_cruise.py 
# =========================================================================================


def cruise_gait_hint_changed(hint, kwargs, now, g):
    if enabled('GAIT'):
        print(f"[GAIT] locomotion_hint {hint} -> {kwargs['locomotion_hint']} after "
              f"{now - g._gait_hint_since:.1f} s of plans asking for it.")


def cruise_first_plan_not_usable(last, p):
    if enabled('CRUISE'):
        print(f"[CRUISE] First plan {last}: {p.get('status')} {p.get('error', '')}")


def cruise_no_start_in_cruise(why):
    if enabled('CRUISE'):
        print(f"[CRUISE] The attempt does not start in cruise ({why}).")


def cruise_turn_on_spot_towards_next_cell(dyaw, back):
    if enabled('CRUISE'):
        print(f"[CRUISE] {dyaw:+.0f} deg to turn towards the next cell: on the spot inside the new "
              f"command, without stopping first" + (" (then tail first)" if back else "") + ".")


def cruise_start(self, c, path_len, adv, turn_stop):
    if enabled('CRUISE'):
        print(f"[CRUISE] Start from node {self.robot_node_id} towards the goal "
              f"({self.target_x:.2f}, {self.target_y:.2f}): {len(c.ids) - 1} nodes, {path_len:.2f} m, "
              f"{adv:.2f} m confirmed" + (f" (rotation not clear at node {turn_stop})" if turn_stop else "") + ".")


def cruise_handoff_start(t_hand):
    if enabled('CRUISE'):
        import time
        print(f"[CRUISE] Hand-off: this cruise starts {time.time() - t_hand:.1f} s after the previous "
              f"one ended, with the robot still walking.")


def cruise_plan_without_data(c, plan):
    if enabled('CRUISE'):
        print(f"[CRUISE] Plan {c.last_version}: {plan['status']} {plan.get('error', '')}")


def cruise_main_thread_timing(turn_t, poll_s, send_s):
    """The [CRUISE] Main thread line: interval between two turns of the cruise loop and what
    the network requests of a turn cost (feedback + pose, path sent). A turn longer than the
    planning period means some plans are never read."""
    if enabled('CRUISE'):
        import numpy as np
        ms = lambda a, q: f"{1000 * float(np.percentile(a, q)):.0f}" if len(a) else "-"
        dt = np.diff(turn_t) if len(turn_t) > 1 else np.zeros(0)
        print(f"[CRUISE] Main thread: turn every p50/p90 {ms(dt, 50)}/{ms(dt, 90)} ms, feedback + pose "
              f"{ms(poll_s, 50)}/{ms(poll_s, 90)} ms, path sent {ms(send_s, 50)}/{ms(send_s, 90)} ms "
              f"({len(turn_t)} turns, {len(send_s)} sends timed)")


def cruise_state_client_summary(c):
    if enabled('CRUISE'):
        print(f"[CRUISE] {c.state_client.summary()}")


def cruise_stall_give_up(self, CRUISE_STALL_M):
    if enabled('STALL'):
        print(f"[STALL] {self.cruise_stalls} cruises in a row of less than "
              f"{CRUISE_STALL_M:.2f} m towards ({self.target_x:.2f}, {self.target_y:.2f}): "
              f"the way confirmed at the start is not one the cruise can walk. I give up "
              f"entering ({self.target_row},{self.target_col}) from here.")


def cruise_no_path_to_cell(self):
    if enabled('CRUISE'):
        print(f"[CRUISE] Attempt on cell ({self.target_row},{self.target_col}) ended: no path in "
              f"the graph to any goal of the cell from here.")


def cruise_blocked_on_spot(BLOCKED_ON_SPOT, BLOCK_STILL_MAX, BLOCK_STILL_M, why):
    if enabled('CRUISE'):
        print(f"[CRUISE] {BLOCKED_ON_SPOT.capitalize()}: {BLOCK_STILL_MAX} goals left without the robot "
              f"moving {BLOCK_STILL_M:.2f} m, no other goal asked for ({why}).")


def cruise_block(why, self):
    if enabled('CRUISE'):
        print(f"[CRUISE] Block: {why}. The goal ({self.target_x:.2f}, {self.target_y:.2f}) is left, "
              f"the planning thread chooses the next one.")


def cruise_plan(f, plan, note, ahead, r):
    if enabled('CRUISE'):
        import time
        import numpy as np
        print(f"[CRUISE] Plan {plan['version']}" + (f" ({note})" if note else "") + f": {ahead:.2f} m confirmed ahead"
              + (" up to the goal" if plan['to_goal'] else f" ({f['reason']})")
              + (f", rotation not clear at node {plan['turn_stop']}" if plan['turn_stop'] else "")
              + f", {len(plan['ids'])} nodes to the goal"
              + (", PATH CHANGED" if plan['replanned'] else "")
              + f" | cycle {plan['cycle_s']:.2f} s"
              + (" (" + " ".join(f"{k} {v:.2f}" for k, v in plan['phases'].items()) + ")"
                 if plan.get('phases') else "")
              + (f", Spot grid +{plan['grid_dt']:.2f} s" if plan.get('grid_dt') is not None else "")
              # how long the plan waited before the main thread read it
              + (f", read after {1000 * (time.time() - plan['time']):.0f} ms" if plan.get('time') else "")
              + f", robot at {100 * r['deviation']:.0f} cm from the line"
              + (f", goal area seen {100 * plan['cell_seen']:.0f}%" if plan.get('cell_seen') is not None else "")
              # The terrain the gait is chosen from (first GAIT_LOOKAHEAD_M of the confirmed
              # stretch): worst slope (90th percentile of the plane, along or across) and
              # roughness -- to compare with the ground under the feet (gpe, trajectory.csv).
              + (f", terrain {np.degrees(np.arctan(plan['terrain'][0])):.1f} deg "
                 f"rough {100 * plan['terrain'][1]:.1f} cm" if plan.get('terrain') else "")
              + (" | edges: slopes {0} recomputed, {1} kept, {2} untouched, {3} out (live scan)".format(*plan['edges'])
                 + (f", {plan['edges'][4]} nodes pruned" if plan['edges'][4] else "")
                 if plan.get('edges') else ""))


def cruise_goal_left_rotation_not_clear(gx, gy, row, col):
    if enabled('TARGET'):
        print(f"[TARGET] Goal ({gx:.2f}, {gy:.2f}) of cell ({row},{col}) left for this attempt "
              f"(not excluded for the mission: the rotation is not clear where the robot is).")


def cruise_new_goal_while_walking(sw):
    if enabled('CRUISE'):
        print(f"[CRUISE] New goal ({sw['goal'][0]:.2f}, {sw['goal'][1]:.2f}) in cell ({sw['cell'][0]},"
              f"{sw['cell'][1]}) chosen while walking (the previous one has no path any more): "
              f"{sw['n_nodes']} nodes, prepared in the planning thread in {sw['prep_s']:.2f} s.")


def cruise_next_cell_prepared(what, nxt, sw):
    if enabled('CRUISE'):
        print(f"[CRUISE] {what}: next cell ({nxt[0]},{nxt[1]}), goal ({sw['goal'][0]:.2f}, {sw['goal'][1]:.2f}), "
              f"{sw['n_nodes']} nodes, prepared in the planning thread in {sw['prep_s']:.2f} s.")


def cruise_pose_not_readable_standing(e):
    if enabled('CRUISE'):
        from spot_explorer.robot.errors import describe
        print(f"[CRUISE] Pose not readable while waiting for the robot to stand: {describe(e)}")


def cruise_stop_on_edge_node(prev_id, next_id, nid, why, px, py, x, y):
    if enabled('NODE'):
        import numpy as np
        print(f"[NODE] stop (cruise): on edge {prev_id}->{next_id}, robot node {nid} ({why}) at "
              f"({px:.2f}, {py:.2f}), {float(np.hypot(px - x, py - y)):.2f} m from ({x:.2f}, {y:.2f})")


def cruise_end(reason, walked, duration, n_plans, planner, n_sends, pc, x, y, self):
    if enabled('CRUISE'):
        print(f"[CRUISE] End: {reason}. {walked:.2f} m in {duration:.1f} s "
              f"({walked / max(duration, 1e-6):.2f} m/s), {n_plans} plans ({planner.cycles} cycles, "
              f"{planner.replans} path changes), {n_sends} sends, at most {100 * pc.max_deviation:.1f} cm "
              f"from the line. Robot at ({x:.2f}, {y:.2f}), node {self.robot_node_id}, "
              f"{len(self.path_waypoints)} nodes to the goal.")


def cruise_cycle_times(times):
    if enabled('CRUISE'):
        print(f"[CRUISE] Cycle times (median, s): {times}")


# =========================================================================================
# mission/attempt_scan.py 
# =========================================================================================


def attempt_scan_map_initialized_new_persistent_global():
    if enabled('MAP'):
        print("[MAP] Initialized new persistent global occupancy map.")


def attempt_scan_map_initialized_new_persistent_global_2():
    if enabled('MAP'):
        print("[MAP] Initialized new persistent global terrain map (height).")


def attempt_scan_timing_local_update_full_build(t_build, _upd):
    if enabled('TIMING'):
        import time
        print(f"[TIMING] {'local update' if _upd and _upd[2] else 'full build'} "
              f"of the graph: {time.perf_counter() - t_build:.2f} s")


def attempt_scan_edges_edges_discarded_once_live(self):
    if enabled('EDGES'):
        from spot_explorer.planning import edge_evaluation
        print(f"[EDGES] {self.prm_graph.live_veto_last} edges discarded at once by the live "
              f"scan (they pass less than {edge_evaluation.LIVE_PREFILTER_OD_M:.2f} m from an "
              f"obstacle just seen), before the slope.")


def attempt_scan_fail_valid_goal_cell_current(self):
    if enabled('FAIL'):
        print(f"[FAIL] No valid goal in cell ({self.target_row},{self.target_col}) from the current position")


def attempt_scan_graph_disconnected_robot_start_coordinates(self):
    if enabled('GRAPH DISCONNECTED'):
        print(f" -> Robot start coordinates: ({self.robot_x:.2f}, {self.robot_y:.2f})")


def attempt_scan_graph_disconnected_cell_target_coordinates(self):
    if enabled('GRAPH DISCONNECTED'):
        print(f" -> Cell target coordinates: ({self.target_x:.2f}, {self.target_y:.2f})")


def attempt_scan_edges_edges_out_graph_because(n_live, prm):
    if enabled('EDGES'):
        print(f"[EDGES] {n_live} edges out of the graph because of the live scan "
              f"({prm.live_veto_last} re-evaluated, {prm.live_prune_last} "
              f"beyond the refresh radius), before the slope.")


def attempt_scan_nodes_nodes_discarded_less_than(pruned_nodes):
    if enabled('NODES'):
        from spot_explorer import config as P
        print(f"[NODES] {len(pruned_nodes)} nodes discarded: less than "
              f"{P.PRM_NODE_MIN_CLEARANCE_M:.2f} m of free space where we see them "
              f"(first: {pruned_nodes[:8]}).")


def attempt_scan_no_path_to_goal(self):
    if enabled('NO PATH'):
        print(
            f"[NO PATH] No path in the graph from node {self.robot_node_id} to the goal node "
            f"{self.goal_id}: {self.prm_graph.why_no_path(self.robot_node_id, self.goal_id)}.")


# =========================================================================================
# mission/cell_attempt.py 
# =========================================================================================

def cell_attempt_attempt_trying_enter_cell_current(self):
    if enabled('ATTEMPT'):
        print(f"\n[ATTEMPT] Trying to enter cell ({self.target_row},{self.target_col}) from the current position "
              f"(start in the planning thread)...")


def cell_attempt_battery_interrupting_attempt_cell_low(self):
    if enabled('BATTERY'):
        print(f"[BATTERY] Interrupting the attempt on cell ({self.target_row},"
              f"{self.target_col}) for the low-battery return.")


def cell_attempt_failed(self):
    if enabled('ATTEMPT'):
        print(f"[ATTEMPT] Cell ({self.target_row},{self.target_col}): {self.env._attempt_fail_why}.")


def cell_attempt_no_path_from_thread(k):
    if enabled('ATTEMPT'):
        from spot_explorer.mission import attempt_cruise
        print(f"[ATTEMPT] No path from the planning thread within {attempt_cruise.START_PLAN_WAIT_S:.0f} s "
              f"(try {k + 1} of {attempt_cruise.START_TRIES}).")


def cell_attempt_failed_cell_retried_later(self):
    if enabled('ATTEMPT'):
        print(f"[ATTEMPT] Cell ({self.target_row},{self.target_col}): "
              f"{self.env._attempt_fail_why}: a failure of the cell, retried later.")


def cell_attempt_failed_goal(self):
    if enabled('ATTEMPT'):
        print(f"[ATTEMPT] Cell ({self.target_row},{self.target_col}): "
              f"{self.env._attempt_fail_why}: a failure of the goal.")


def cell_attempt_cruise_ended_new_cruise(why, restarts, MAX_CRUISE_RESTARTS):
    if enabled('ATTEMPT'):
        print(f"[ATTEMPT] The cruise ended ({why}): a new cruise from here "
              f"({restarts} of {MAX_CRUISE_RESTARTS}).")


def cell_attempt_no_start_from_thread(self, why):
    if enabled('ATTEMPT'):
        from spot_explorer.mission import attempt_cruise
        print(f"[ATTEMPT] Cell ({self.target_row},{self.target_col}): no start from the planning thread "
              f"after {attempt_cruise.START_TRIES} tries ({why}): a failure of the cell, retried later.")


def cell_attempt_cell_already_seen(self, frac):
    if enabled('SEEN'):
        from spot_explorer.mission import attempt_common
        print(f"[SEEN] Cell ({self.target_row},{self.target_col}): {100 * frac:.0f}% of it already in the "
              f"global map (threshold {100 * attempt_common.CELL_SEEN_FRACTION:.0f}%): explored without entering it.")


# =========================================================================================
# mission/cell_rules.py 
# =========================================================================================

def cell_rules_cell_blocked_candidates_inside(r, c):
    if enabled('CELL RULES'):
        print(f"[CELL RULES] Cell ({r},{c}) blocked: every candidate point is inside "
              f"an obstacle seen in the global map.")


def cell_rules_cell_failed(choice, why, n, MAX_FAILURES):
    if enabled('CELL RULES'):
        print(f"[CELL RULES] Cell ({choice.row},{choice.col}) failed ({why}), {choice.describe_entry()}"
              + f": {n} failure{'s' if n > 1 else ''}"
              + (f", set aside until a way enters it elsewhere." if n >= MAX_FAILURES else "."))


# =========================================================================================
# mission/cells.py 
# =========================================================================================

def cells_visited_cell_marked_visited_value(row, col):
    if enabled('VISITED'):
        print(f"[VISITED] Cell ({row},{col}) marked as visited (value 1)")


def cells_error_cannot_mark_cell_visited(row, col):
    if enabled('ERROR'):
        print(f"[ERROR] Cannot mark cell ({row},{col}) as visited: outside the grid")


def cells_blocked_cell_marked_blocked_value(row, col):
    if enabled('BLOCKED'):
        print(f"[BLOCKED] Cell ({row},{col}) marked as blocked (value -1)")


def cells_error_cannot_mark_cell_blocked(row, col):
    if enabled('ERROR'):
        print(f"[ERROR] Cannot mark cell ({row},{col}) as blocked: outside the grid")


def cells_ok_origin_set_world_coordinates(x, y):
    if enabled('OK'):
        print(f"[OK] Origin set at world coordinates ({x:.2f}, {y:.2f})")


def cells_ok_initial_orientation(yaw):
    if enabled('OK'):
        import numpy as np
        print(f"[OK] Initial orientation: {np.rad2deg(yaw):.1f}°")


def cells_ok_starting_cell_marked_visited(start_row, start_col):
    if enabled('OK'):
        print(f"[OK] Starting cell ({start_row}, {start_col}) marked as visited")


def cells_info_robot_centre_grid_between(x, y, grid_x, grid_y):
    if enabled('INFO'):
        print(f"[INFO] Robot centre at ({x:.2f}, {y:.2f}) -> grid ({grid_x:.2f}, {grid_y:.2f}): between two cells or outside the grid")


def cells_cell_map():
    if enabled('OTHER'):
        print("\n--- Cell map ---")


def cells_line(row):
    if enabled('OTHER'):
        print(" ".join(str(cell) for cell in row))


def cells_current_cell(self):
    if enabled('OTHER'):
        print(f"Current cell: {self.current_cell}")


def cells_line_2():
    if enabled('OTHER'):
        print("-----------------------\n")


# =========================================================================================
# mission/exploration.py 
# =========================================================================================


def exploration_battery_end_exploration_low_battery(left):
    if enabled('BATTERY'):
        print(f"[BATTERY] End of exploration for low battery: {len(left)} cells not done.")


def exploration_end_cell_reachable_start_attempts(attempts):
    if enabled('END'):
        print(f"[END] No cell reachable from the start: {attempts} attempts on the neighbouring "
              f"cells, no way in the graph (obstacles all around: see the [CELL RULES] lines). "
              f"Move the robot onto free terrain and try again.")


def exploration_end_exploration_finished_cells_closed(left, groups):
    if enabled('END'):
        print(f"[END] Exploration finished with {len(left)} cells not done: "
              + "; ".join(f"{k} {', '.join(f'({r},{c})' for r, c in v)}" for k, v in groups.items()) + ".")


def exploration_progress_end_exploration_cells_closed(closed, total, pct, visited, blocked, area_txt, time_txt, bat_txt, final):
    if enabled('PROGRESS'):
        print(f"[PROGRESS] {'End of exploration: ' if final else ''}{closed}/{total} cells closed "
              f"({pct:.0f}%): {visited} visited, {blocked} blocked, {total - closed} to do | "
              f"{area_txt}\n            {time_txt} | {bat_txt}")


def exploration_fall_got_up_after_move():
    if enabled('FALL'):
        print("[FALL] Got up after the move with GraphNav.")


def exploration_final_scan_last_scan_around_robot():
    if enabled('FINAL SCAN'):
        print("[FINAL SCAN] Last scan around the robot before going back to the start...")


def exploration_final_scan_careful_local_grid_received():
    if enabled('FINAL SCAN'):
        print("[FINAL SCAN] CAREFUL: local grid not received, carrying on without the final scan.")


def exploration_final_scan_done_last_scan_global():
    if enabled('FINAL SCAN'):
        print("[FINAL SCAN] Done: the last scan is in the global maps.")


def exploration_visiting_order(env, self):
    if enabled('CONFIG'):
        from spot_explorer import config as P
        print(f"[CONFIG] Visiting order: {env.visit_order_name(P.MISSION_VISIT_ORDER)} "
              f"(from {P.MISSION_VISIT_ORDER}), first cells "
              + " ".join(f"({r},{c})" for r, c in self.path[:8])
              + (" ..." if len(self.path) > 8 else ""))


def exploration_visited_seen_from_outside(row, col, border):
    if enabled('VISITED'):
        print(f"[VISITED] Cell ({row},{col}) seen from {-border:.1f} m outside: no GraphNav "
              f"waypoint of its own.")


def exploration_cell_rules_next(choice):
    if enabled('CELL RULES'):
        print(f"[CELL RULES] Next: {choice.describe()}.")


def exploration_cell_unreachable_now(choice):
    if enabled('CELL RULES'):
        print(f"[CELL RULES] Cell ({choice.row},{choice.col}) unreachable now (no goal with a "
              f"path): not a failure, skipped at the next choice.")


def exploration_cell_already_seen(r, c, frac, here, dist):
    if enabled('SEEN'):
        from spot_explorer.mission import attempt_common
        print(f"[SEEN] Cell ({r},{c}): {100 * frac:.0f}% of it already in the global map "
              f"(threshold {100 * attempt_common.CELL_SEEN_FRACTION:.0f}%) before moving there: "
              f"explored without going, "
              + ("the robot is in it: its GraphNav waypoint here." if here else
                 f"centre {dist:.1f} m from the robot: no GraphNav waypoint of its own."))


def exploration_coverage(final, area, parts):
    if enabled('COVERAGE'):
        print(f"[COVERAGE] {'End: ' if final else ''}area seen {100 * area:.0f}%"
              + (f" ({'; '.join(parts)})" if parts else ""))


# =========================================================================================
# mission/frontier.py 
# =========================================================================================

def frontier_goal(end, gx, gy, row, col, dist, frontier_node, start_node, prm, front, fx, fy, beyond):
    if enabled('FRONTIER'):
        import numpy as np
        print(f"[FRONTIER] Goal: node {end} at ({gx:.2f}, {gy:.2f}) in cell ({row},{col}), cost "
              f"{dist[frontier_node]:.2f} from " + (f"node {start_node} (where the robot is going)" if start_node is not None else "the robot") + f", {prm.route_distance(frontier_node):.2f} m from the route; "
              f"{len(front)} frontier nodes"
              + (f"; {float(np.hypot(gx - fx, gy - fy)):.2f} m beyond the frontier node {frontier_node} "
                 f"({fx:.2f}, {fy:.2f}), not seen yet" if beyond is not None else "") + ".")


def goal_source_intro(tag, intro):
    """First line of a goal source (frontier, serpentine): how it chooses the goals."""
    log(tag, intro)


def frontier_goal_not_reached(tag, gx, gy, self, FRONTIER_REFUSED_RADIUS_M, failures):
    if enabled(tag):
        print(f"[{tag}] Goal ({gx:.2f}, {gy:.2f}) not reached "
              f"({getattr(self.env, '_attempt_fail_why', None) or 'attempt failed'}): no goal within "
              f"{FRONTIER_REFUSED_RADIUS_M} m of it for the rest of the mission ({failures} failed in a row).")


def frontier_end_exploration(tag, stat, why_end):
    if enabled(tag):
        from spot_explorer.records import MISSION_STATS
        print(f"[{tag}] End of the exploration: {why_end}, after "
              f"{MISSION_STATS.get(f'{stat}_goals', 0)} goals ({MISSION_STATS.get(f'{stat}_goals_failed', 0)} failed).")


def frontier_first_scan(tag, row, col):
    if enabled(tag):
        print(f"[{tag}] First scan: attempt on the cell of the robot ({row},{col}), goal on the robot.")


# =========================================================================================
# mission/mission_prm.py 
# =========================================================================================

def mission_prm_plan_paths_allowed_only_cells(cells, allowed, prm):
    if enabled('PLAN'):
        print(f"[PLAN] Paths allowed only in cells {sorted(cells)}: {len(allowed)} nodes out of "
              f"{len(prm.nodes)}. If a non-visited cell must be crossed, I give up this "
              f"side and move to another cell.")


# =========================================================================================
# mission/planning_cycle.py 
# =========================================================================================

def planning_cycle_refresh_incremental(n_new, n_reused, n_untouched, settled):
    if enabled('REFRESH'):
        print(f"[REFRESH] Incremental: slopes recomputed on {n_new} edges (new or better "
              f"seen), profile kept on {n_reused}, {n_untouched} edges untouched"
              + (f", {settled} settled (not checked)." if settled else "."))


def planning_cycle_replan_from_node(next_id, new_ids, self):
    if enabled('CRUISE'):
        print(f"[CRUISE] Replan from node {next_id}: {len(new_ids)} nodes to the goal (cycle {self.cycles}).")


def planning_cycle_replan_from_robot(robot, new_ids, nx, ny, self):
    if enabled('CRUISE'):
        print(f"[CRUISE] Replan from the robot at ({robot[0]:.2f}, {robot[1]:.2f}) via node {new_ids[0]} "
              f"({nx:.2f}, {ny:.2f}): {len(new_ids)} nodes to the goal (cycle {self.cycles}).")


def planning_cycle_edge_walked_closed(edge, frontier, self):
    if enabled('CRUISE'):
        print(f"[CRUISE] Edge being walked {edge[0]}->{edge[1]} closed by {frontier['reason']}: "
              f"path from the robot (cycle {self.cycles}).")


def planning_cycle_path_closed(frontier, edge, tmp, self):
    if enabled('CRUISE'):
        print(f"[CRUISE] Path closed by {frontier['reason']} on edge "
              f"{'robot' if edge[0] == tmp else edge[0]}->{edge[1]}: "
              f"another way (cycle {self.cycles}).")


def planning_cycle_cruise_diag_heading(self, wrap, d, robot, gap, last, flip, prev_id, next_id, from_robot, ids, confirmed, backward):
    if enabled('CRUISE-DIAG'):
        import numpy as np
        print(f"[CRUISE-DIAG] cycle {self.cycles}: path asks heading {np.degrees(wrap(d)):.0f} deg, robot "
              f"{np.degrees(robot[2]):.0f} deg (gap {gap:+.0f})"
              + (f", FLIPPED from {np.degrees(last):.0f} deg of the previous plan" if flip else "")
              + f" | robot ({robot[0]:.2f}, {robot[1]:.2f}) on edge {prev_id}->{next_id}, path "
              f"{'from the robot' if from_robot else 'from the edge'}, nodes {list(ids)[:5]}, first points "
              f"{[(round(float(p[0]), 2), round(float(p[1]), 2)) for p in confirmed[:3]]}, backward {list(backward)[:3]}")


def planning_cycle_rotation_not_clear_no_way(where, closed, exits, self):
    if enabled('CRUISE'):
        print(f"[CRUISE] Rotation not clear at {where}: {len(closed)} exits out of {exits} closed, "
              f"no other way from there (cycle {self.cycles}).")


def planning_cycle_rotation_not_clear_new_path(where, closed, exits, via, ids, advance, stop, self):
    if enabled('CRUISE'):
        print(f"[CRUISE] Rotation not clear at {where}: {len(closed)} exits out of {exits} closed, "
              f"new path through node {via}, {len(ids)} nodes to the goal, {advance:.2f} m confirmed"
              + (f", rotation not clear at node {stop}" if stop is not None else "") + f" (cycle {self.cycles}).")


# =========================================================================================
# mission/recovery.py 
# =========================================================================================


def recovery_retreat_travelled_leg_recorded_do():
    if enabled('RETREAT'):
        print("[RETREAT] No travelled leg recorded: I do not know where I came from, "
              "I do not back up.")


def recovery_retreat_recorded_travelled_legs_exhausted():
    if enabled('RETREAT'):
        print("[RETREAT] Recorded travelled legs exhausted.")


def recovery_retreat_am_where_last_recorded(gap):
    if enabled('RETREAT'):
        print(f"[RETREAT] I am not where the last recorded leg ended (distance {gap:.2f} m, "
              f"e.g. after a move with GraphNav): I do not back up blind.")


def recovery_retreat_way_back_leg_long(seg_len):
    if enabled('RETREAT'):
        from spot_explorer import config as P
        print(f"[RETREAT] The way-back leg is {seg_len:.2f} m long (beyond "
              f"{P.RETREAT_MAX_SEGMENT_M:.1f} m): I do not retrace it backwards.")


def recovery_retreat_way_back_leg_towards(from_x, from_y):
    if enabled('RETREAT'):
        print(f"[RETREAT] The way-back leg towards ({from_x:.2f}, {from_y:.2f}) "
              f"is obstructed in the current scan. I stop here.")


def recovery_retreat_leg_going_back_towards(max_segments, from_x, from_y, seg_len, done):
    if enabled('RETREAT'):
        print(f"[RETREAT] Leg {done + 1}/{max_segments}: going back towards "
              f"({from_x:.2f}, {from_y:.2f}), {seg_len:.2f} m backwards.")


def recovery_retreat_way_back_stopped_after(dist):
    if enabled('RETREAT'):
        print(f"[RETREAT] The way back stopped after {dist:.2f} m. "
              f"Interrupting the retreat.")


def recovery_retreat_completed_legs_travelled_backwards(done, total):
    if enabled('RETREAT'):
        print(f"[RETREAT] Completed: {done} legs, {total:.2f} m travelled backwards.")


def recovery_retreat_leg_travelled():
    if enabled('RETREAT'):
        print("[RETREAT] No leg travelled.")


# =========================================================================================
# mission/run.py 
# =========================================================================================

def run_closure_positions_not_readable(e):
    if enabled('CLOSURE'):
        from spot_explorer.robot.errors import describe
        print(f"[CLOSURE] wp_0 or robot position not readable ({describe(e)}): shortcuts without them.")


def run_no_estop():
    if enabled('ESTOP'):
        print("[ESTOP] --no-estop: no software E-Stop of ours; the robot answers to the E-Stop "
              "already registered (tablet).")


def run_sim_robot(robot):
    if enabled('SIM'):
        print("[SIM] " + robot.describe() + ".")


def run_sim_world(robot):
    if enabled('SIM'):
        print("[SIM] " + robot.world_summary() + ".")


def run_motors_powering_on():
    if enabled('ROBOT'):
        print("[ROBOT] Powering on the motors...")


def run_motors_on():
    if enabled('ROBOT'):
        print("[ROBOT] Motors on.")


def run_config_goals():
    if enabled('CONFIG'):
        from spot_explorer import config as P
        from spot_explorer.mission import frontier
        print(f"[CONFIG] Goals: {P.MISSION_GOALS} (--goals)"
              + (f", {frontier.FRONTIER_BEYOND_M:g} m beyond the frontier (--frontier-beyond)"  # ADD 26-11
                 if P.MISSION_GOALS == 'frontier' and frontier.FRONTIER_BEYOND_M > 0 else ""))


def run_config_grid_not_valid(e, _rows, _cols, _src):
    if enabled('CONFIG'):
        print(f"[CONFIG] {e} (grid {_rows} x {_cols}, source: {_src}). Mission not started.")


# =========================================================================================
# mission/summary.py 
# =========================================================================================

def summary_mission_stats():
    if enabled('OTHER'):
        print("================ [MISSION STATS] ================")


def summary_gait_tier_distribution_total(total_gait):
    if enabled('OTHER'):
        print(f"Gait tier distribution (total {total_gait} steps):")


def summary_line(tier, count, pct):
    if enabled('OTHER'):
        print(f"  {tier:10s}: {count:6d}  ({pct:5.1f}%)")


def summary_total_replans_replan_count():
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_STATS
        print(f"Total replans: {MISSION_STATS['replan_count']}")


def summary_cruises_and_cells():
    """The continuous motion and the cells: cruises, cells chosen and closed, attempt starts,
    ends of the cruises, PRM nodes discarded and scan bundles."""
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_STATS
        g = MISSION_STATS.get
        print(f"Cruises: {g('cruises', 0)}, {g('cruise_m', 0.0):.1f} m in {g('cruise_s', 0.0):.0f} s"
              + (f" ({g('cruise_m', 0.0) / g('cruise_s', 1.0):.2f} m/s)" if g('cruise_s') else "")
              + f", {g('cruise_plans', 0)} plans, {g('cruise_replans', 0)} path changes while walking, "
              f"at most {g('cruise_max_dev_cm', 0.0):.0f} cm from the line, "
              f"path from the robot (edge walked closed) {g('cruise_from_robot', 0)}, "
              f"edges closed by the frontier {g('cruise_edge_drops', 0)}, "
              f"plans skipped (more than 20 cm from the robot) {g('cruise_stale_plans', 0)}")
        print(f"Cells: chosen near {g('cell_choices_near', 0)} / far (GraphNav) {g('cell_choices_far', 0)}; "
              f"done while walking with the next one prepared in the planning thread {g('cruise_switches', 0)} "
              f"(waits at the goal {g('cruise_switch_waits_at_goal', 0)}, next cell late beyond the wait "
              f"{g('cruise_switch_timeouts', 0)}), hand-offs to the next attempt {g('cruise_handoffs', 0)}; "
              f"closed because seen: in cruise {g('cruise_seen_handoffs', 0)}, at the attempt start "
              f"{g('cells_seen_only', 0)}, before moving {g('cells_seen_before_moving', 0)}"
              + (f"; on the way {g('cells_on_the_way')}" if g('cells_on_the_way') else ""))
        print(f"Attempt starts from the planning thread: {g('thread_first_turns', 0)}, no start in cruise "
              f"{g('thread_first_turn_fallbacks', 0)}, failed {len(g('start_failures', []))}; cell failures "
              f"{g('cell_failures', 0)}, cruises that did not walk {g('cruise_stalls', 0)}; goals chosen again "
              f"while walking {g('cruise_goal_repicks', 0)}")
        exits = g('cruise_exits') or {}
        if exits:
            print("Ends of the cruises: " + ", ".join(f"{k} {v}" for k, v in sorted(exits.items(), key=lambda kv: -kv[1])))
        for f in g('start_failures', []):
            print(f"Attempt start failed on cell ({f['cell'][0]},{f['cell'][1]}): {f['reason']}")
        print(f"PRM nodes discarded as inside obstacles: {MISSION_STATS['nodes_pruned']}; scan bundles "
              f"{MISSION_STATS.get('scan_bundles', 0)}, dropped because the saver was behind "
              f"{MISSION_STATS.get('bundle_drops', 0)}")


def summary_goals_excluded_mission_goals():
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_STATS
        print(f"Goals excluded for the mission: {MISSION_STATS['goals_refused']}, choices without "
              f"reachable points: {MISSION_STATS['goals_unreachable']}")


def summary_prm_edge_refreshes_prm(tot_r):
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_STATS
        print(f"PRM edge refreshes: {MISSION_STATS['prm_refresh']} done, "
              f"{MISSION_STATS['prm_refresh_skipped']} skipped because without events"
              + (f" ({100.0 * MISSION_STATS['prm_refresh_skipped'] / tot_r:.0f}% of turns saved)"
                 if tot_r else ""))


def summary_falls_falls_got_up():
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_STATS
        print(f"Falls: {MISSION_STATS['falls']}, got up by itself: {MISSION_STATS['self_rights']}")


def summary_graphnav_moves_successful_graphnav():
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_STATS
        print(f"GraphNav moves successful: {MISSION_STATS['graphnav_ok']}, failed: {MISSION_STATS['graphnav_fail']}")


def summary_odometry_drift_drift_samples():
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_STATS
        print(f"Odometry drift: {MISSION_STATS['drift_samples']} measurements at GraphNav arrivals, "
              f"maximum {MISSION_STATS['drift_max_m']:.2f} m, last {MISSION_STATS['drift_last_m']:.2f} m "
              f"(details in drift.csv)")


def summary_spot_loop_closure_sdk():
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_STATS
        print(f"Spot loop closure: {MISSION_STATS['sdk_loop_calls']} calls, "
              f"{MISSION_STATS['sdk_loop_s']:.0f} s, {MISSION_STATS['sdk_loop_edges']} edges, "
              f"{MISSION_STATS['sdk_loop_partial']} ended at the time limit, "
              f"{MISSION_STATS['sdk_loop_failures']} failed attempts")


def summary_graphnav_re_anchorings_robot():
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_STATS
        print(f"GraphNav re-anchorings (robot lost): {MISSION_STATS.get('graphnav_relocalizations', 0)} successful, "
              f"{MISSION_STATS.get('graphnav_relocalization_fail', 0)} failed | "
              f"edges removed by the live scan in the refreshes: {MISSION_STATS.get('live_arc_vetoes', 0)}")


def summary_scans_discarded_layers_missing(lg_main, lg_trk):
    if enabled('OTHER'):
        print(f"Scans discarded (layers missing or misaligned): main loop "
              f"{getattr(lg_main, 'rejected_scans', 0)}, check while moving {getattr(lg_trk, 'rejected_scans', 0)}")


def summary_scan_bundles_saved_scan():
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_STATS
        print(f"Scan bundles saved: {MISSION_STATS['scan_bundles']}")


def summary_battery():
    if enabled('OTHER'):
        from spot_explorer.records import MISSION_CTX
        print(MISSION_CTX['battery'].summary())


def summary_timing_breakdown_measured_time(tot):
    if enabled('TIMING'):
        print(f"[TIMING] Breakdown of the measured time ({tot:.0f} s):")


def summary_timing_line(phase, sec, tot):
    if enabled('TIMING'):
        print(f"  {phase:22s} {sec:8.1f} s  ({100.0 * sec / tot:5.1f}%)")


def summary_timing_line_2():
    if enabled('TIMING'):
        print("===================================================\n")


def summary_bundles_still_being_written():
    if enabled('DATA SAVE'):
        print("[DATA SAVE] Scan bundles still being written after 30 s: the summary goes on.")


# =========================================================================================
# perception/global_maps.py 
# =========================================================================================


def global_maps_saved(t0):
    if enabled('MAP'):
        import time
        print(f"[MAP] Global maps saved in {time.perf_counter() - t0:.2f} s.")


# =========================================================================================
# perception/spot_grid.py 
# =========================================================================================

def spot_grid_grid_local_grid_data_format():
    if enabled('GRID'):
        print('[GRID] Local grid data format not recognized.')


def spot_grid_warning_single_request_layers_failed(e):
    if enabled('WARNING'):
        print(f"[WARNING] Single request for the layers failed 3 times in a row ({e}): from now on "
              f"I ask for them one at a time (with alignment check).")


def spot_grid_warning_failed_fetch_layer(t, e):
    if enabled('WARNING'):
        from spot_explorer.robot.errors import describe
        print(f"[WARNING] Failed to fetch layer '{describe(t)}': {describe(e)}")


def spot_grid_warning_local_grid_rotated_degrees(ref):
    if enabled('WARNING'):
        print(f"[WARNING] The local grid is rotated by {ref[2]:.2f} degrees relative to VISION: "
              f"the cell indices assume no rotation. To be reported.")


def spot_grid_error_local_grids_usable_after(max_attempts, problem, self):
    if enabled('ERROR'):
        print(f"[ERROR] Local grids not usable after {max_attempts} attempts: "
              f"{problem or 'no layer downloaded'} (scans discarded so far: {self.rejected_scans}).")


def spot_grid_ground_filter_ground_estimable_source_ref(label, info):
    if enabled('GROUND-FILTER'):
        print(f"[GROUND-FILTER] {label}: ground not estimable ({info.get('source')}, "
              f"{info.get('n_ref', 0)} reference cells) -- filter not applied")


def spot_grid_ground_filter_above_cells_discarded_up(label, info):
    if enabled('GROUND-FILTER'):
        print(f"[GROUND-FILTER] {label}: {info['n_above']} cells discarded, up to "
              f"{info['max_above']:.2f} m above the ground (ground z={info['ground_z']:.3f}, "
              f"estimated {info['source']} on {info['n_ref']} cells)")


def spot_grid_ground_filter_unwritten_cells_never_written(label, info):
    if enabled('GROUND-FILTER'):
        print(f"[GROUND-FILTER] {label}: {info['n_unwritten']} cells never written by the sensors "
              f"({info.get('n_unwritten_below', 0)} below the ground) -> treated as not seen"
              + (f", height {info['quota_unwritten']:+.4f} m" if info.get('quota_unwritten') is not None else ""))


def spot_grid_low_obstacles_dropped(ground_label):
    if enabled('LOW-OBSTACLES'):
        from spot_explorer.perception import low_obstacles
        print(f"[LOW-OBSTACLES] {ground_label}: {low_obstacles.HISTORY.dropped_last} obstacle cells "
              f"low and intermittent ignored (see low_obstacles).")


def spot_grid_local_grids_not_usable(self):
    if enabled('ERROR'):
        print(f"[ERROR] Local grids not usable: {self.last_fetch_problem}.")


# =========================================================================================
# planning/edge_stats.py 
# =========================================================================================

def edge_stats_slopes_edges_vetoed_slope_longitudinal(where, p):
    if enabled('SLOPES'):
        from spot_explorer.perception import slopes
        print(f"[SLOPES] {where}: edges vetoed for slope -- longitudinal {p['long']} "
              f"(max {p['max_long']:.2f}), lateral {p['lat']} (max {p['max_lat']:.2f}), "
              f"{p['new']} never vetoed before; {p['flip']} verdict changes near the threshold "
              f"(threshold {slopes.SLOPE_THRESHOLD:.2f}).")


def edge_stats_prm_mission_summary():
    if enabled('OTHER'):
        print("\n================ [PRM MISSION SUMMARY] ================")


def edge_stats_slope_source_used_edge(total_sources):
    if enabled('OTHER'):
        print(f"Slope source used in the edge cost (total {total_sources} queries):")


def edge_stats_line(src, count, pct):
    if enabled('OTHER'):
        print(f"  {src:15s}: {count:6d}  ({pct:5.1f}%)")


def edge_stats_vetoes_distinct_edges_brackets():
    if enabled('OTHER'):
        print("Vetoes -- DISTINCT edges (and, in brackets, total evaluations, which count the same edge "
              "at every refresh):")


def edge_stats_longitudinal_lateral_occupancy(self):
    if enabled('OTHER'):
        print(f"  longitudinal: {len(self.vetoed_arcs_longitudinal)} ({self.veto_count_longitudinal})  "
              f"lateral: {len(self.vetoed_arcs_lateral)} ({self.veto_count_lateral})  "
              f"occupancy: {len(self.vetoed_arcs_occupancy)} ({self.veto_count_occupancy})")


def edge_stats_maximum_slope_measured_edge(self):
    if enabled('OTHER'):
        from spot_explorer.perception import slopes
        print(f"Maximum slope measured on an edge -- longitudinal: {self.max_slope_seen['long']:.3f}, "
              f"lateral: {self.max_slope_seen['lat']:.3f} (veto threshold {slopes.SLOPE_THRESHOLD:.3f})")


def edge_stats_edge_profile_geometry_base():
    if enabled('OTHER'):
        from spot_explorer.perception import slopes
        print(f"Edge profile geometry -- base {slopes.SLOPE_BASELINE_M:.2f} m, "
              f"lateral slice +/-{slopes.LATERAL_SLICE_HALF_WIDTH_M:.2f} m")


def edge_stats_cost_weights_alpha_beta(self):
    if enabled('OTHER'):
        print(f"Cost weights -- alpha={self.alpha}, beta(long)={self.beta}, "
              f"beta_lateral={self.beta_lateral}, gamma={self.gamma}")


def edge_stats_slope_veto_flips_near(self):
    if enabled('OTHER'):
        print(f"Slope veto flips near the threshold (possible oscillation): {self.slope_flip_count}")


def edge_stats_line_2():
    if enabled('OTHER'):
        print("=========================================================\n")


# =========================================================================================
# planning/goal.py 
# =========================================================================================

def goal_target_goal_cell_excluded_rest(x, y, row, col, why):
    if enabled('TARGET'):
        print(f"[TARGET] Goal ({x:.2f}, {y:.2f}) of cell ({row},{col}) excluded for the "
              f"rest of the mission: {why}.")


def goal_target_cell_centre_discarded_point(cell_row, cell_col, min_clear, center_reason):
    if enabled('TARGET'):
        print(f"[TARGET] Cell ({cell_row},{cell_col}): centre {center_reason or 'discarded'} and "
              f"no point of the cell at least {min_clear:.2f} m from obstacles. "
              f"No valid goal.")


def goal_target_cell_using_geometric_centre(cell_row, cell_col, bx, by, state, flag_txt, reach_note):
    if enabled('TARGET'):
        print(f"[TARGET] Cell ({cell_row},{cell_col}): using the geometric centre "
              f"({bx:.2f}, {by:.2f}), {state}{flag_txt}{reach_note}.")


def goal_target_cell_centre_using_seen(cell_row, cell_col, center_reason, bx, by, flag_txt, reach_note, n_seen, chosen, blocked, rows):
    if enabled('TARGET'):
        print(f"[TARGET] Cell ({cell_row},{cell_col}): centre {center_reason}, using the "
              f"{'free' if chosen['seen'] else 'unknown'} point ({bx:.2f}, {by:.2f}), {chosen['dc']:.2f} m "
              f"from the centre{flag_txt}{reach_note}  [free={n_seen} unknown={len(rows) - n_seen} "
              f"discarded={len(blocked)} tight={sum(r['tight'] for r in rows)} "
              f"on_border={sum(r['edge'] for r in rows)} refused={sum(r['refused'] for r in rows)}]")


# =========================================================================================
# planning/mission_graph.py 
# =========================================================================================

def mission_graph_graph_local_update_re_evaluated(added, todo, todo_all):
    if enabled('GRAPH'):
        print(f"[GRAPH] Local update: re-evaluated {len(todo)} pairs out of {len(todo_all)} "
              f"(near the areas with new data), {added} allowed; the others stay as they were.")


def mission_graph_graph_edges_allowed_out_pairs(added, where, n_fast, self):
    if enabled('GRAPH'):
        print(f"[GRAPH] {added} edges allowed out of {self.n_edges} pairs of the "
              f"{'graph' if self.is_random else 'lattice'} ({self.n_nodes} nodes, {where}); "
              f"{n_fast} in an area without data, with the geometric cost only")


def mission_graph_graph_spacing_aligned_cell_side(requested, spacing_m, cell_size_m, n_div):
    if enabled('GRAPH'):
        print(f"[GRAPH] Spacing aligned to the cell side: {requested:.3f} -> {spacing_m:.4f} m "
              f"(= {cell_size_m:.1f}/{n_div}); it is the condition for every cell centre "
              f"to be a lattice node.")


def mission_graph_graph_cell_centres_outside_lattice(border_margin_m, rows, cols, cell_center_ids):
    if enabled('GRAPH'):
        print(f"[GRAPH] {rows * cols - len(cell_center_ids)} cell centres outside the lattice "
              f"(border margin {border_margin_m:.2f} m): those cells have no goal.")


def mission_graph_graph_line(mg):
    if enabled('GRAPH'):
        print(mg.report())


def mission_graph_graph_rings_would_reach_beyond(rings, ring_reach, prm_reach):
    if enabled('GRAPH'):
        print(f"[GRAPH] {rings} rings would reach {ring_reach:.2f} m, beyond the "
              f"PRM reach {prm_reach:.2f} m: I stop there.")


def mission_graph_graph_cell_centres_outside_area(border_margin_m, rows, cols, cell_center_ids):
    if enabled('GRAPH'):
        print(f"[GRAPH] {rows * cols - len(cell_center_ids)} cell centres outside the area "
              f"(border margin {border_margin_m:.2f} m): those cells have no goal.")


# =========================================================================================
# planning/roadmap.py 
# =========================================================================================

def roadmap_node_attached_node_new_node(label, nid, nx, ny, x, y):
    if enabled('NODE'):
        import numpy as np
        print(f"[NODE] {label}: attached to node {nid} at ({nx:.2f}, {ny:.2f}), "
              f"{float(np.hypot(nx - x, ny - y)):.2f} m from ({x:.2f}, {y:.2f}) -- no new node")


# =========================================================================================
# planning/safe_frontier.py 
# =========================================================================================

def safe_frontier_arcverificationtracker_safe_frontier_started():
    if enabled('FRONTIER'):
        print("[FRONTIER] Thread of the safe frontier and of the planning started.")


def safe_frontier_arcverificationtracker_stopped():
    if enabled('OTHER'):
        print('ArcVerificationTracker stopped.')


def _safe_frontier_logger():
    """The logger of planning/safe_frontier.py (only to the terminal: mission_log.txt gets the
    print of the same function)."""
    import logging
    return logging.getLogger('spot_explorer.planning.safe_frontier')


def safe_frontier_thread_bug(where, e, tb):
    _safe_frontier_logger().error(f"Bug in the {where}: {e}")
    if enabled('PLANNING'):
        from spot_explorer.robot.errors import describe
        print(f"[PLANNING] Bug in the {where} ({describe(e)}): the thread stops, the main thread "
              f"raises it.\n{tb}")


def safe_frontier_robot_error_frontier(e):
    _safe_frontier_logger().error(f"Robot error computing the frontier: {e}")
    if enabled('FRONTIER'):
        from spot_explorer.robot.errors import describe
        print(f"[FRONTIER] Robot error computing the frontier (check while moving): {describe(e)}")


def safe_frontier_robot_error_planning(e):
    _safe_frontier_logger().error(f"Robot error in the planning cycle: {e}")
    if enabled('PLANNING'):
        from spot_explorer.robot.errors import describe
        print(f"[PLANNING] Robot error in the planning cycle: {describe(e)}")


# =========================================================================================
# records.py 
# =========================================================================================


def records_heights_ground_plane_available_using(e):
    if enabled('HEIGHTS'):
        from spot_explorer.robot.errors import describe
        print(f"[HEIGHTS] Ground plane not available ({describe(e)}): using the body height.")


def records_heights_ground_plane_no_gpe_frame():
    if enabled('HEIGHTS'):
        print("[HEIGHTS] Ground plane not available (no 'gpe' frame): using the body height.")


def records_heights_height_reference_ground_mission(z0, source):
    if enabled('HEIGHTS'):
        print(f"[HEIGHTS] Height reference = ground at mission start: z={z0:.3f} m in the VISION frame "
              f"({source}), i.e. {z0:+.2f} m.")


def records_log_full_copy_output_file(file_path):
    if enabled('LOG'):
        print(f"[LOG] Full copy of the output to file: {file_path}")


def records_step_timer_report(self, total):
    if enabled('TIMING'):
        print(f"[TIMING] {self.label}: {total:.2f} s | "
              + " | ".join(f"{step} {s:.2f}" for step, s in self.steps))


# =========================================================================================
# robot/battery.py 
# =========================================================================================

def battery_battery_charge_available_robot_state():
    if enabled('BATTERY'):
        print("[BATTERY] Charge not available in the robot state: no "
              "low-battery return until it can be read.")


def battery_battery_reading_failed(e):
    if enabled('BATTERY'):
        from spot_explorer.robot.errors import describe
        print(f"[BATTERY] Reading failed ({describe(e)}).")


def battery_battery_return_stop_exploring_close(self):
    if enabled('BATTERY'):
        print(f"[BATTERY] RETURN: {self.reason_txt}. I stop exploring and close the mission "
              f"as at the end of exploration: final scan, saving, return to wp_0 with "
              f"GraphNav.")


def battery_reading(where, self, b):
    if enabled('BATTERY'):
        print(f"[BATTERY] {where}: {self.describe(b)}")


# =========================================================================================
# robot/connection.py 
# =========================================================================================

def connection_ok_stop_needed_simulated_robot(name):
    if enabled('OK'):
        print(f"[OK] E-Stop '{name}' not needed: simulated robot")


def connection_ok_stop_activated_released(name):
    if enabled('OK'):
        print(f"[OK] E-Stop '{name}' activated and released")


def connection_estop_robot_stopped():
    if enabled('ESTOP'):
        print("[ESTOP] Robot stopped")


def connection_estop_robot_free_move():
    if enabled('ESTOP'):
        print("[ESTOP] Robot free to move")


def connection_estop_removed():
    if enabled('ESTOP'):
        print("[ESTOP] Our E-Stop removed from the robot (configuration back to empty)")


# =========================================================================================
# robot/errors.py 
# =========================================================================================

def optional_part_skipped(what, e):
    """An optional part (errors.optional) failed: one line and the mission goes on. what starts
    with the [TAG] of the part, which decides whether the line is written."""
    import re
    m = re.match(r'\[([A-Z][A-Z0-9 _-]*)\]', what)
    if enabled(m.group(1) if m else 'OTHER'):
        from spot_explorer.robot.errors import describe
        print(f"{what}: skipped after an error ({describe(e)}).")


# =========================================================================================
# robot/motion.py 
# =========================================================================================

def motion_fall_robot_ground_reason(st):
    if enabled('FALL'):
        print(f"[FALL] Robot on the ground at ({st['x']:.2f}, {st['y']:.2f}): {st['reason']}.")


def motion_fall_attempt_cleared_clearable_faults(attempt, st):
    if enabled('FALL'):
        from spot_explorer.robot.motion import SELF_RIGHT_MAX_ATTEMPTS
        print(f"[FALL] Attempt {attempt}/{SELF_RIGHT_MAX_ATTEMPTS}: cleared {len(st['clearable'])} "
              f"faults, self-righting in progress...")


def motion_fall_after_self_righting_body(st):
    if enabled('FALL'):
        print(f"[FALL] After self-righting the body is still tilted "
              f"(roll {st['roll']:.0f}, pitch {st['pitch']:.0f} deg).")


def motion_fall_got_up_attempt_standing(attempt, st):
    if enabled('FALL'):
        print(f"[FALL] Got up at attempt {attempt}: standing again at "
              f"({st['x']:.2f}, {st['y']:.2f}).")


def motion_fall_after_stand_command_robot(st):
    if enabled('FALL'):
        print(f"[FALL] After the stand command the robot is not standing ({st['reason'] or 'state'}).")


def motion_fall_attempt_failed(attempt, e):
    if enabled('FALL'):
        from spot_explorer.robot.errors import describe
        print(f"[FALL] Attempt {describe(attempt)} failed: {describe(e)}")


def motion_stop_move_interrupted(reason):
    if enabled('STOP'):
        print(f"[STOP] Move interrupted: {reason}")


def motion_stop_move_interrupted_2():
    if enabled('STOP'):
        print("[STOP] Move interrupted.")


def motion_stop_could_stop_robot(e):
    if enabled('STOP'):
        from spot_explorer.robot.errors import describe
        print(f"[STOP] Could not stop the robot: {describe(e)}")


def motion_move_communication_error_during_move(rpc_errors, e):
    if enabled('MOVE'):
        from spot_explorer.robot.errors import describe
        from spot_explorer.robot.motion import MOVE_MAX_RPC_ERRORS
        print(f"[MOVE] Communication error during the move ({describe(rpc_errors)}/"
              f"{MOVE_MAX_RPC_ERRORS}): {describe(e)}")


def motion_move_goal_reached_travelled_out(distance_traveled, mobility_feedback, dx, dy):
    if enabled('MOVE'):
        import numpy as np
        print(f"[MOVE] Goal not reached: travelled {distance_traveled:.2f} m out of "
              f"{float(np.hypot(dx, dy)):.2f} requested (command status "
              f"{mobility_feedback.status}).")


def motion_move_rotation_completed_deg_out(turned, distance_traveled, dyaw):
    if enabled('MOVE'):
        import numpy as np
        print(f"[MOVE] Rotation completed: {turned:+.0f} deg out of "
              f"{np.degrees(float(dyaw)):+.0f} requested (the body centre moved "
              f"{distance_traveled:.2f} m while turning).")


def motion_move_arrived_travelled_out_requested(distance_traveled, dx, dy):
    if enabled('MOVE'):
        import numpy as np
        print(f"[MOVE] Arrived: travelled {distance_traveled:.2f} m out of "
              f"{float(np.hypot(dx, dy)):.2f} requested.")


def motion_fall_could_read_robot_state(where, e):
    if enabled('FALL'):
        from spot_explorer.robot.errors import describe
        print(f"[FALL] Could not read the robot state ({describe(where)}): {describe(e)}")


def motion_fall_detected_fall_falls_mission(where):
    if enabled('FALL'):
        from spot_explorer.records import MISSION_STATS
        print(f"[FALL] Detected {where} (fall no. {MISSION_STATS['falls']} of the mission).")


def motion_fall_fall_point_marked_dangerous(n, st):
    if enabled('FALL'):
        from spot_explorer import config as P
        print(f"[FALL] Fall point ({st['x']:.2f}, {st['y']:.2f}) marked as dangerous "
              f"in the map: disk of {P.FALL_HAZARD_RADIUS_M:.1f} m ({n} cells), the planner will avoid it.")


def motion_gait_terrain_level_slope_roughness(tier, gradient, roughness, params):
    if enabled('GAIT'):
        print(f"[GAIT] Terrain level: {tier} (slope={gradient:.3f}, roughness={roughness:.3f}) -> "
              f"locomotion_hint={params['locomotion_hint']}, swing_height={params['swing_height']}, "
              f"ground_mu_hint={params['ground_mu_hint']}, "
              f"vel_max={params['max_linear_vel']:.2f} m/s, rot_max={params['max_angular_vel']:.2f} rad/s")


def motion_info_reaching_point_without_rotating(distance, dyaw):
    if enabled('INFO'):
        import numpy as np
        print(f"[INFO] Reaching the point without rotating ({distance:.2f} m, "
              f"{np.degrees(dyaw):.0f} deg from the nose)...")


def motion_fail_rotation_failed_forward_move():
    if enabled('FAIL'):
        print(f"[FAIL] Rotation failed: the forward move does not start.")


def motion_fail_move_reported_successful_but(distance_traveled, distance):
    if enabled('FAIL'):
        print(f"[FAIL] Move reported as successful but only {distance_traveled:.2f}m travelled "
              f"out of {distance:.2f}m requested -- treated as a real mechanical failure (probably "
              f"an undetected physical obstacle).")


def motion_stop_condition_not_readable(e):
    if enabled('STOP'):
        from spot_explorer.robot.errors import describe
        print(f"[STOP] Stop condition not readable, going on: {describe(e)}")


def motion_path_communication_error(self, MOVE_MAX_RPC_ERRORS, e):
    if enabled('PATH'):
        from spot_explorer.robot.errors import describe
        print(f"[PATH] Communication error while following the path ({self._rpc_errors}/"
              f"{MOVE_MAX_RPC_ERRORS}): {describe(e)}")


def motion_path_final_point_blocked():
    if enabled('PATH'):
        print(f"[PATH] Spot reports the final point blocked (its obstacle map): carrying on "
              f"while the robot moves.")


# =========================================================================================
# robot/photos.py 
# =========================================================================================

def photos_cameras_not_available(e):
    if enabled('PHOTO'):
        from spot_explorer.robot.errors import describe
        print(f"[PHOTO] Cameras not available, no photos: {describe(e)}")


def photos_saved(name, written, t0):
    if enabled('PHOTO'):
        import time
        print(f"[PHOTO] {name}: {len(written)} photos in {time.perf_counter() - t0:.2f} s (photos/).")


# =========================================================================================
# sim/robot.py 
# =========================================================================================

def robot_sim_simulated_robot(robot):
    if enabled('SIM'):
        print("[SIM] SIMULATED ROBOT: " + robot.describe() + ".")


# =========================================================================================
# GOALS AND TRAVEL (serpentine, cruise or GraphNav)
# =========================================================================================
def serpentine_goal(k, n, px, py, node, gx, gy, row, col, cost, start_node, skipped):
    if enabled('SERPENTINE'):
        print(f"[SERPENTINE] Goal: point {k + 1} of {n} ({px:.2f}, {py:.2f}), node {node} at "
              f"({gx:.2f}, {gy:.2f}) in cell ({row},{col}), cost {cost:.2f} from "
              + (f"node {start_node} (where the robot is going)" if start_node is not None else "the robot")
              + f"; {skipped} points before it already seen.")


def travel_decision(row, col, how):
    if enabled('TRAVEL'):
        print(f"[TRAVEL] Cell ({row},{col}): {how}.")


def cruise_wait_next_cell_at_goal(dt, wait_s):
    if enabled('CRUISE'):
        print(f"[CRUISE] At the goal of the cell done, {dt:.1f} s after asking the next "
              f"cell: standing until it is prepared (at most {wait_s:.0f} s).")


def cruise_new_goal_while_walking(sw):
    if enabled('CRUISE'):
        print(f"[CRUISE] New goal ({sw['goal'][0]:.2f}, {sw['goal'][1]:.2f}) in cell ({sw['cell'][0]},"
              f"{sw['cell'][1]}) chosen while walking (the previous one has no path any more): "
              f"{sw['n_nodes']} nodes, prepared in the planning thread in {sw['prep_s']:.2f} s.")
