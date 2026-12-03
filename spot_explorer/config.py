"""
Mission parameters: the numbers and options that are changed in the field.

Each parameter is explained next to it; why it has its value (the field tests behind it) is in
CHANGELOG.md. Parameters that belong to one module stay in that module: grids and maps in
perception/, graph in planning/roadmap.py and planning/edge_evaluation.py, frontier in
planning/safe_frontier.py, motion in robot/motion.py.

The command-line arguments of run_mission.py (--length, --width, --start, ...) override these
values for one mission. The code reads them as config.NAME when it uses them, so the tests
(test_replay.py, test_e2e_loop.py) can change them too.
"""
import numpy as np

from spot_explorer.perception import geometry

# =========================================================================================
# The mission: size, node graph, edges
# =========================================================================================
# The mission area (mission/area.py): a rectangle MISSION_LENGTH_M ahead of the robot at
# power-on x MISSION_WIDTH_M to its left. The area and the graph are built from these values.
# For one mission: --length --width of run_mission.py.
MISSION_LENGTH_M = 14.0
MISSION_WIDTH_M = 16.0

# Where the robot stands in the area, looking at it from above with the robot's forward
# direction up (see area.py):
#     'top-left'      'top-centre'      'top-right'
#     'centre-left'   'centre'          'centre-right'
#     'bottom-left'   'bottom-centre'   'bottom-right'
# 'bottom-right': the area opens ahead and to the left of the robot; 'bottom-left': ahead and to
# the right; 'top-...': the area is behind the robot; 'centre': the robot in the middle. The
# robot stands on one of the points of the area (every 2 m, the first 1 m inside the border):
# 1 m inside the borders near it. From the command line: --start.
MISSION_START_POSITION = 'bottom-right'

# Where the goals come from:
#   'serpentine' the points of a serpentine over the area (strips 2 m apart, a point every 2 m),
#              in order, skipping those whose surroundings are already seen (mission/serpentine.py);
#   'frontier' the cheapest frontier node from the robot, with the serpentine route as a cost
#              (mission/frontier.py).
# From the command line: --goals.
MISSION_GOALS = 'serpentine'

# The graph nodes (see planning/graph_nodes.py): the points of the area, then random nodes with
# MISSION_RANDOM_DISTRIBUTION ('uniform', 'poisson', 'jittered', 'halton').
# From the command line: --distribution --density --seed.
MISSION_RANDOM_DISTRIBUTION = 'poisson'
# Nodes per m2: a bit more helps in narrow passages.
MISSION_RANDOM_DENSITY = 9.0
MISSION_RANDOM_SEED = None              # None = drawn at random, and written in the log
MISSION_POISSON_MIN_DIST_M = None       # None = 0.75 / sqrt(density)

# Edges: every pair of nodes between PRM_MIN_EDGE_M and PRM_MAX_EDGE_M apart is linked. With
# shorter edges a path becomes a chain of many nodes, each a possible rotation, which is a
# problem in narrow corridors. PRM_MAX_EDGE_M is also the radius within which the graph refresh
# rebuilds the candidate pairs. From the command line: --min-edge --max-edge.
PRM_MIN_EDGE_M = 0.5
PRM_MAX_EDGE_M = 1.25
PRM_CONNECTION_RADIUS_M = 3.0


# ==================================================================
# Goal of an attempt (the cruise, mission/attempt_cruise.py).
#   GOAL_REACHED_TOLERANCE_M -- the robot has arrived within this distance of the goal: the
#                               frontier stops the robot's centre FRONTIER_BODY_HALF_LENGTH_M +
#                               FRONTIER_MARGIN_M (0.65 m) before the first point that is not
#                               free, and the arrival tolerance is the same distance.
# ==================================================================
GOAL_REACHED_TOLERANCE_M = geometry.FRONTIER_BODY_HALF_LENGTH_M + geometry.FRONTIER_MARGIN_M

# --- GraphNav trail -------------------------------------------------------------------------
# GraphNav walks forwards, with Boston Dynamics' localization and obstacle avoidance, along a
# trail of waypoints left on the way (see graphnav_drop_breadcrumb).
GRAPHNAV_WAYPOINT_MIN_SPACING_M = 0.75   # minimum distance between two breadcrumbs

# --- Shortcuts in the GraphNav graph --------------------------------------------------------
# Every waypoint is linked only to the previous one, so the GraphNav graph is a chain along the
# way taken and GraphNav walks only on its edges: going back to a waypoint one metre away but
# recorded long before would retrace the whole chain. Before every GraphNav move
# (graphnav_add_shortcuts) the shortest way to the destination is computed over all the pairs
# of waypoints less than GRAPHNAV_SHORTCUT_MAX_M apart, without a direct edge, whose straight
# line is seen free in the global map with GRAPHNAV_SHORTCUT_MARGIN_M of margin; only the
# shortcuts that way uses are created. Never through areas not seen. GraphNav keeps its own
# obstacle avoidance during the move.
# GRAPHNAV_SHORTCUT_MARGIN_M is measured from the occupied cells (already within 0.15 m of an
# obstacle): 0.30 + 0.15 = 0.45 m from the obstacle, wide because the edges are long.
GRAPHNAV_SHORTCUTS = True
GRAPHNAV_SDK_LOOP_CLOSURE = True
# Spot's full loop closure (with ICP) runs once at the end of the mission, before the anchoring
# and the return to wp_0: its edges, corrected on the scans, are the only ones that correct the
# drift of the downloaded map. GRAPHNAV_SDK_LOOP_BUDGET_FINAL_S is the processing time on Spot's
# side (Params.timeout_seconds); Spot returns the edges found so far when it expires, usually
# 10-20 s late. During the mission the trips use only our shortcuts.
GRAPHNAV_SDK_LOOP_BUDGET_FINAL_S = 45.0
GRAPHNAV_SHORTCUT_MAX_M = 3.0
GRAPHNAV_SHORTCUT_MARGIN_M = 0.30
# Maximum length of the edges Spot's loop closure creates.
GRAPHNAV_SDK_LOOP_MAX_M = 2.0
# A PRM node with less free space than this cannot be reached by the frontier: discarded.
PRM_NODE_MIN_CLEARANCE_M = geometry.FRONTIER_CLEARANCE_M   # 0.30

# A goal done with the robot within GOAL_WAYPOINT_RADIUS_M of it gets a GraphNav waypoint where
# the robot is (exploration.Mission._on_visited); a goal seen from further gets none (the
# breadcrumbs of the cruise are there anyway). 1.35 m: the waypoint was made with the robot in
# the goal's 2 m cell or at most 0.35 m outside it, before the cells were removed (03-12-2026).
GOAL_WAYPOINT_RADIUS_M = 1.35
# What counts as SEEN for the exploration: the coverage ([COVERAGE], the end at 97%), the
# serpentine points skipped or left as seen, the frontier nodes. None = every cell of the scan
# window, up to ~1.9 m from the robot (2.7 in the corners), as always. A number = only the cells
# observed at most this far from the robot (global_maps.GlobalGrid.mark_seen); the occupancy map
# and the planning keep the whole window. Real scans of October: up to 1.5 m an obstacle reads
# free 16-17% of the times (the borders of the obstacles), at 1.75-2.0 m 29%, in the corners
# 38-50% (CHANGELOG 03-12). --seen-range for one mission.
SEEN_RANGE_M = None
# Failed replan (the updated graph has no path to the goal): if from the robot the graph still
# reaches at least REPLAN_FAIL_ROBOT_FREE_NODES nodes, the goal is isolated, not the robot, and
# it is refused and the next goal is chosen at once (attempt_cruise._on_no_path).
REPLAN_FAIL_ROBOT_FREE_NODES = 6

# ==================================================================
# Mission data.
#   Nothing is drawn during the mission: every figure is saved as data in a <name>_vis.npz (see
#   visualize_grid_with_candidates) and drawn afterwards with tools/mission_viewer.py.
#   SAVE_SCAN_BUNDLES -- one .npz for every scan of the navigation loop, in scans/: the raw
#       layers from Spot (terrain, terrain_valid, obstacle_distance), the derived ones used to
#       decide, the georeferencing (grid origin and cell size, robot pose, estimated ground), path, frontier
#       and decision. Read by mission_viewer.py, mission_report.py and test_replay.py. ~0.3 MB
#       per scan.
# ==================================================================
SAVE_SCAN_BUNDLES = True
# Extra Spot layers saved in the bundles, with a separate request that does not touch the
# navigation (spot_grid.LocalGrid.extra_layers), to tell vegetation from solid obstacles
# afterwards. Each layer has <name>_origin and <name>_cell next to it, since its grid may differ
# from the others. () = off.
SAVE_EXTRA_LAYERS = ('intensity', 'no_step')
# Photos from the five body cameras (robot.photos) at a confirmed block (same name as the
# BLOCKED_n.npz) and when GraphNav stops (STUCK, no route, ...), in MissionMap/<mission>/photos/,
# with the camera pose in VISION and the intrinsics: what the robot had in front. ~0.3 s and
# ~0.3 MB each time. False = off.
SAVE_BLOCK_PHOTOS = True

# Radius of the disk marked as dangerous in the global map around the point of a fall (see
# motion.check_and_recover_fall and GlobalGrid.mark_hazard).
FALL_HAZARD_RADIUS_M = 0.5

# ==================================================================
# Retreat (see retreat_along_traveled_path).
#   RETREAT_MAX_SEGMENTS  -- legs already walked to retrace backwards at most: enough to get out
#                            of a pocket, not to go back to the start.
#   RETREAT_MIN_SEGMENT_M -- shorter legs are skipped (not worth a command of their own).
# ==================================================================
RETREAT_MAX_SEGMENTS = 3
RETREAT_MIN_SEGMENT_M = 0.20
#   RETREAT_CONTINUITY_M  -- it backs up along a recorded leg only if the robot is where that leg
#                            ended. After a GraphNav move (which records no legs) the last leg
#                            may be metres away, and the robot would walk there backwards, blind.
#   RETREAT_MAX_SEGMENT_M -- longer legs are not retraced.
RETREAT_CONTINUITY_M = 0.50
RETREAT_MAX_SEGMENT_M = 2.50

# ==================================================================
# GraphNav moves: to distant goals, going back, and the return to wp_0. They all go
# through navigation.graphnav_navigate_to, which:
#   - has a time limit (GRAPHNAV_TIMEOUT_S), so a fallen robot or one without a route does not
#     block the mission;
#   - limits the speed (GRAPHNAV_MAX_*_VEL): these are the longest moves of the mission;
#   - treats STATUS_LOST as a failure, with the robot standing, after the re-anchoring attempts:
#     it never declares arrival on a waypoint when the robot could be elsewhere.
# ==================================================================
MAX_FALLS_PER_MISSION = 3      # at the third fall the robot gets up and the mission stops

# Battery (see battery.py). The charge is read at every loop turn and before and after the
# GraphNav moves, and goes into battery.csv with the consumption per minute and per metre. Below
# BATTERY_RETURN_PCT, for BATTERY_RETURN_CONFIRM readings in a row, the mission stops exploring
# and closes as usual: final scan, saving, return to wp_0 with GraphNav. 30% is provisional, to
# tune on the measured consumption (battery.csv and the [BATTERY] line of the return). 0 = no
# return (the charge is measured anyway).
BATTERY_RETURN_PCT = 30.0
BATTERY_RETURN_CONFIRM = 2     # readings in a row below the threshold (against an isolated value)
BATTERY_SAMPLE_S = 5.0         # at most one reading every this many seconds in the loop
GRAPHNAV_TIMEOUT_S = 240.0
# A return to wp_0 stopped within this distance (STUCK, timeout) is still not a success, but the
# fiducial and the drift are measured anyway (see graphnav_return_to_start).
GRAPHNAV_RETURN_NEAR_M = 1.0

GRAPHNAV_MAX_LINEAR_VEL_MPS = 0.5
GRAPHNAV_MAX_ANGULAR_VEL_RPS = 0.6

# --- GraphNav localization -------------------------------------------------------------------
# Outdoors GraphNav's localizer can get lost even with a sound map, and a lost robot has every
# move rejected. So:
#   1. a [LOCALIZATION] line at every breadcrumb when something changes, to see when and why it
#      gets lost (Spot's loss detector);
#   2. re-anchoring: if GraphNav is lost, it relocalizes on the nearest waypoint according to our
#      poses, with the initial guess from odometry (waypoint_tform_ko of the graph times
#      ko_tform_body now: exact up to the drift), refined by Spot's ICP. Then it navigates again;
#   3. a permissive loss detector in the GraphNav moves.
GRAPHNAV_LOST_DETECTOR_STRICTNESS = 'LOST_DETECTOR_STRICTNESS_PERMISSIVE'   # None = Spot's one

# Heading on arrival of the GraphNav trips to distant goals and of the returns to breadcrumbs (the
# final return to wp_0 always keeps the starting heading):
#   'toward_goal'  facing the goal to attempt (trips to distant goals) or the goal of
#                  the attempt (returns): the first move after arrival starts almost straight;
#   'waypoint'     the heading the robot had when it created the waypoint;
#   'free'         GraphNav does not turn at the end (ignore_final_yaw).
GRAPHNAV_ARRIVAL_HEADING = 'toward_goal'
GRAPHNAV_ARRIVAL_HEADING_MIN_M = 0.5   # goal closer than this to the waypoint: direction not reliable, the waypoint's is used
GRAPHNAV_MAX_RELOCALIZATIONS = 3       # re-anchorings per single GraphNav move
GRAPHNAV_RELOC_MAX_DIST_M = 0.5        # ICP search radius around the guess
GRAPHNAV_RELOC_MAX_YAW_RAD = float(np.radians(20.0))
GRAPHNAV_RELOC_MAX_WP_DIST_M = 3.0     # beyond this distance from the nearest waypoint it is not tried


# Starting fiducial. At start-up a fiducial seen by any camera (the rear one too) is searched
# for and remembered: it goes into the snapshot of wp_0, the robot localizes on it, and on the
# return to wp_0 it is searched again to measure the odometry drift of the whole mission. Spot
# only recognizes AprilTag fiducials (family 36h11, the Boston Dynamics ones), not ArUco.
#   START_FIDUCIAL_ID     -- None = the nearest, any ID; a number = only that one.
#   START_FIDUCIAL_WAIT_S -- how long to wait for Spot to see it (right after standing up it
#                            takes a while).
START_FIDUCIAL_ID = None
START_FIDUCIAL_WAIT_S = 3.0
# Correction of the return to wp_0 with the starting fiducial (graphnav_correct_wp0_with_fiducial).
# GraphNav can report arrival while far from the start: it compares the scans with those of the
# waypoint, and in a place with few references it gets it wrong. The tag does not move, so the
# robot position in its frame gives the true offset. Beyond WP0_FIDUCIAL_TOLERANCE_M the robot
# relocalizes on the tag and goes back to wp_0, at most WP0_FIDUCIAL_MAX_CORRECTIONS times.
# False = measurement only.
WP0_FIDUCIAL_CORRECTION = True
WP0_FIDUCIAL_TOLERANCE_M = 0.30
WP0_FIDUCIAL_MAX_CORRECTIONS = 2
