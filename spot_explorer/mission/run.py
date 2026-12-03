"""Mission start-up and shutdown, emergency shutdown, command line (see run_mission.py)."""
import math
import os
import sys
import time
from time import sleep
from datetime import datetime

import bosdyn.client
import bosdyn.client.lease
import bosdyn.client.util
import bosdyn.geometry
from bosdyn.client.robot_command import (RobotCommandBuilder, RobotCommandClient, blocking_stand)
from types import SimpleNamespace
from spot_explorer.graphnav import apriltags
from spot_explorer.graphnav import map_recording
from spot_explorer.graphnav import map_shortcuts
from spot_explorer.graphnav import navigation
from spot_explorer.robot import motion
from spot_explorer.perception import gait
from spot_explorer.perception import geometry
from spot_explorer.perception import global_maps
from spot_explorer.perception import slopes
from spot_explorer.perception import spot_grid
from spot_explorer.robot import connection
from spot_explorer.mission import cells
from spot_explorer.planning import safe_frontier
from spot_explorer.robot import battery
from spot_explorer.robot import photos
from spot_explorer.robot.errors import ROBOT_ERRORS, optional

from spot_explorer.planning import roadmap
from spot_explorer.mission import mission_prm
from spot_explorer.planning import graph_nodes

from spot_explorer import config as P
from spot_explorer import REPO_ROOT
from spot_explorer.records import (MISSION_STATS, MISSION_CTX, install_stdout_tee, remove_stdout_tee, set_mission_z0)
from spot_explorer.mission import attempt_common
from spot_explorer.mission import exploration
from spot_explorer.mission import frontier
from spot_explorer.mission import serpentine
from spot_explorer.mission import planning_cycle
from spot_explorer.mission import summary
import argparse
import contextlib
import traceback
from spot_explorer import missionLog as ML

# Where MissionMap/, MissionLogs/ and graph/ are created (the tests move it to a temporary folder).
DATA_ROOT = REPO_ROOT


def _emergency_shutdown(robot, command_client, recordingInterface, exc):
    """
    Mission interrupted (exception or Ctrl+C) with the robot powered and the lease still
    held: stop it, sit it down and power off the motors, then download the GraphNav map,
    which lives only on the robot and would be erased at the start of the next mission.
    Before, the program just exited: robot standing until the software E-Stop, no longer
    renewed, cut the power (~9 s), and map lost. If the robot has fallen it is not sat down
    (it is already on the ground). Each step is tried on its own: never raises from here.

    The only place in the mission that catches every error, on purpose: whatever went wrong
    (a bug included, or a second Ctrl+C), each step that makes the robot safe and keeps the
    map must still be tried.
    """
    fallen = isinstance(exc, motion.RobotFallenError)
    ML.emergency_start(exc, fallen)
    tracker = MISSION_CTX.get('tracker')
    if tracker is not None:
        try:
            tracker.clear_path()
        except BaseException as e:      # emergency: any error, the next steps still run
            ML.emergency_frontier_not_cleared(e)
    if not fallen:
        try:
            motion.stop_robot(command_client, reason="mission interrupted")
            command_client.robot_command(RobotCommandBuilder.synchro_sit_command(),
                                         end_time_secs=time.time() + 20)
            sleep(3)
            robot.power_off(cut_immediately=False)
            ML.emergency_powered_off()
        except BaseException as e:      # emergency: any error, the next steps still run
            ML.emergency_sit_failed(e)
    try:
        recordingInterface.stop_recording()
    except BaseException as e:          # emergency: any error (also: not recording)
        ML.emergency_recording_not_stopped(e)
    try:
        global_maps.save_global_maps(MISSION_CTX.get('global_grid'), MISSION_CTX.get('mission_folder'),
                                      force=True)
    except BaseException as e:          # emergency: any error, the map download still runs
        ML.emergency_maps_not_saved(e)
    try:
        recordingInterface.download_full_graph()
        ML.emergency_map_downloaded()
    except BaseException as e:          # emergency: any error
        ML.emergency_map_not_downloaded(e)


def _mission_folders():
    """Mission folders (graph/, MissionMap/, MissionLogs/ with the date): (graph, data and
    images, logs)."""
    mission_timestamp = datetime.now().strftime("Mission_%d-%m-%Y_%H-%M-%S")
    base = DATA_ROOT
    graph_folder = os.path.join(base, "graph", mission_timestamp)
    mission_map_folder = os.path.join(base, "MissionMap", mission_timestamp)
    mission_log_folder = os.path.join(base, "MissionLogs", mission_timestamp)
    os.makedirs(graph_folder, exist_ok=True)
    os.makedirs(mission_map_folder, exist_ok=True)
    os.makedirs(mission_log_folder, exist_ok=True)
    return graph_folder, mission_map_folder, mission_log_folder


# Where the goals come from (--goals, config.MISSION_GOALS): the mission class of each mode.
GOAL_MODES = {'cells': exploration.Mission, 'frontier': frontier.FrontierMission,
              'serpentine': serpentine.SerpentineMission}


def _grid_size(options, verbose=True):
    """Rows, columns and cell side of the mission grid, and where they come from.

    Default P.MISSION_GRID_ROWS x P.MISSION_GRID_COLS cells of P.MISSION_CELL_SIZE_M. They
    can be changed without touching the code, in order of precedence:
      1. arguments:  python3 run_mission.py --length 14 --width 10 (metres: ahead of the robot and
                     to its left; the cells of --cell m, as many as cover them), or --rows/--cols
      2. variable:   SPOT_MISSION_GRID="rows,cols,cell_side"   e.g. "2,3,3"
    """
    grid_rows, grid_cols, grid_cell = P.MISSION_GRID_ROWS, P.MISSION_GRID_COLS, P.MISSION_CELL_SIZE_M
    _grid_source = "config.MISSION_GRID_*"
    _env_grid = os.environ.get("SPOT_MISSION_GRID", "").strip()
    if _env_grid:
        try:
            _r, _c, _cs = _env_grid.split(",")
            grid_rows, grid_cols, grid_cell = int(_r), int(_c), float(_cs)
            _grid_source = f"SPOT_MISSION_GRID='{_env_grid}'"
        except ValueError:              # not three comma-separated numbers
            if verbose:
                ML.grid_env_invalid(_env_grid, grid_rows, grid_cols, grid_cell)
    _cli = (getattr(options, 'grid_rows', None), getattr(options, 'grid_cols', None),
            getattr(options, 'grid_cell', None))
    if any(v is not None for v in _cli):
        grid_rows = int(_cli[0]) if _cli[0] is not None else grid_rows
        grid_cols = int(_cli[1]) if _cli[1] is not None else grid_cols
        grid_cell = float(_cli[2]) if _cli[2] is not None else grid_cell
        _grid_source = "arguments --rows/--cols/--cell"
    length, width = getattr(options, 'length_m', None), getattr(options, 'width_m', None)
    if length is not None or width is not None:
        # The area in metres; while the cells exist, the cells that cover it (rounded up).
        grid_cols = math.ceil(length / grid_cell - 1e-9) if length is not None else grid_cols
        grid_rows = math.ceil(width / grid_cell - 1e-9) if width is not None else grid_rows
        _grid_source = (f"arguments --length/--width: {grid_cols * grid_cell:g} m ahead x {grid_rows * grid_cell:g} m "
                        f"to the left, the asked "
                        + " x ".join(f"{v:g} m" if v is not None else "default" for v in (length, width))
                        + " rounded up to whole cells")
    return grid_rows, grid_cols, grid_cell, _grid_source


def _start_cell(options, rows, cols):
    """The starting cell (see P.MISSION_START_POSITION, argument --start) and where it comes
    from. ValueError if it is not valid for a rows x cols grid."""
    pos = getattr(options, 'start_position', None)
    source = "argument --start" if pos is not None else "config.MISSION_START_POSITION"
    if pos is None:
        pos = P.MISSION_START_POSITION
    return cells.start_cell_for(pos, rows, cols), source


def _mission_grid(options):
    """The mission grid: EnvironmentMap with columns ahead and rows to the left, and the
    robot's starting cell (see _grid_size and _start_cell)."""
    grid_rows, grid_cols, grid_cell, _grid_source = _grid_size(options)
    ML.mission_grid(grid_rows, grid_cols, grid_cell, _grid_source)
    # Already checked in main() before connecting to the robot.
    start_cell, _pos_source = _start_cell(options, grid_rows, grid_cols)
    _name = cells.describe_start_cell(start_cell, grid_rows, grid_cols)
    r0, c0 = start_cell
    # Extent of the grid around the robot: ahead/behind, left/right.
    _ahead, _behind = (grid_cols - 1 - c0 + 0.5) * grid_cell, (c0 + 0.5) * grid_cell
    _left, _right = (grid_rows - 1 - r0 + 0.5) * grid_cell, (r0 + 0.5) * grid_cell
    ML.mission_start_cell(r0, c0, _name, _ahead, _behind, _left, _right, _pos_source)
    # test_replay reads the [CONFIG] Graph line (see missionLog.mission_lattice_and_graph).
    ML.mission_lattice_and_graph()
    env = cells.EnvironmentMap(rows=grid_rows, cols=grid_cols, cell_size=grid_cell)
    env.start_cell = env.current_cell = start_cell   # set_origin confirms it with the pose
    return env


def _close_mission(robot, robot_state_client, command_client, recordingInterface):
    """After the summary: GraphNav map closure, return to wp_0, sit, power off, map
    download. Not counted in any [TIMING] entry: it is measured separately and printed
    at closure."""
    _t_close = {}
    _t = time.perf_counter()
    try:
        _wp0_id = next((w.id for w in recordingInterface._get_graph(force_refresh=True).waypoints
                        if w.annotations.name == "wp_0"), None)
        _xy_end = connection.getPosition(robot_state_client)[:2]
    except ROBOT_ERRORS as e:
        ML.run_closure_positions_not_readable(e)
        _wp0_id, _xy_end = None, None
    map_shortcuts.graphnav_add_shortcuts(recordingInterface, "before the return to wp_0",
                                         map_edges=True, target_wp_id=_wp0_id, robot_xy=_xy_end)
    recordingInterface.auto_close_loops(True, False)
    recordingInterface.stop_recording()
    # Spot's loop closure only once, before anchoring: its edges, verified on the scans,
    # correct the drift of the downloaded map and shorten the return
    # (see GRAPHNAV_SDK_LOOP_BUDGET_FINAL_S).
    map_shortcuts.graphnav_add_shortcuts(recordingInterface, "map closure", map_edges=False,
                                         loop_closure_s=P.GRAPHNAV_SDK_LOOP_BUDGET_FINAL_S)
    recordingInterface.optimize_anchoring()
    _t_close['map closure and anchoring'] = time.perf_counter() - _t

    _t = time.perf_counter()
    monitor = MISSION_CTX.get('battery')
    if monitor is not None:
        monitor.check("start of the return to wp_0")
    _pct0 = MISSION_STATS.get('battery_last_pct')
    wp0_outcome = navigation.graphnav_return_to_start(recordingInterface, robot_state_client, command_client)
    if wp0_outcome in ('arrived', 'near'):
        # Even when stopped near wp_0 the tag is searched: it measures the drift of the whole mission.
        measure = apriltags.graphnav_check_start_fiducial(robot, robot_state_client)
        # Arrived according to GraphNav but far according to the tag: correction (see
        # WP0_FIDUCIAL_CORRECTION). Not when stopped nearby (STUCK): the way is blocked.
        if wp0_outcome == 'arrived' and measure and measure.get('offset') is not None:
            apriltags.graphnav_correct_wp0_with_fiducial(robot, recordingInterface, robot_state_client,
                                                             command_client, measure['offset'])
    if wp0_outcome != 'arrived':
        ML.wp0_return_failed()
    _t_close['return to wp_0'] = time.perf_counter() - _t
    if monitor is not None:
        monitor.check("end of the return to wp_0")
        _pct1 = MISSION_STATS.get('battery_last_pct')
        if _pct0 is not None and _pct1 is not None:
            # What the return costs: used to tune BATTERY_RETURN_PCT.
            MISSION_STATS['battery_wp0_return_pct'] = round(_pct0 - _pct1, 1)
            ML.wp0_return_battery(_pct0, _pct1, _t_close['return to wp_0'])

    _t = time.perf_counter()
    command_client.robot_command(RobotCommandBuilder.synchro_sit_command(), end_time_secs=time.time() + 20)
    sleep(3)
    robot.power_off(cut_immediately=False)
    _t_close['sit and power off'] = time.perf_counter() - _t

    _t = time.perf_counter()
    recordingInterface.download_full_graph()
    _t_close['map download'] = time.perf_counter() - _t

    ML.closure_timing(_t_close)


def easy_walk(options):
    """The whole mission: robot and GraphNav start-up, graph, cell-by-cell exploration
    (Mission), final scan, summary, return to the start and power-off."""
    robot, lease_client, robot_state_client, client_metadata = connection.setLogInfo(options)
    if getattr(options, 'no_estop', False):
        estop = None
        ML.run_no_estop()
    else:
        estop = connection.SimpleEstop(robot, options.name + "_estop")

    local_grid = spot_grid.LocalGrid(robot)
    MISSION_CTX['local_grid'] = local_grid
    global_grid = global_maps.GlobalGrid()
    MISSION_CTX['global_grid'] = global_grid   # for graphnav_add_shortcuts

    recordingInterface = map_recording.RecordingInterface(robot, options.download_filepath, client_metadata)
    recordingInterface.stop_recording()
    recordingInterface.clear_map()

    # The simulated robot (--sim) has no lease; on the robot nothing changes.
    lease_keepalive = (contextlib.nullcontext() if getattr(robot, 'is_sim', False) else
                       bosdyn.client.lease.LeaseKeepAlive(lease_client, must_acquire=True, return_at_exit=True))
    with lease_keepalive:
        # Folders and log created at once, so the copy of the output to file (mission_log.txt)
        # also captures the whole start-up and graph construction.
        graph_folder, mission_folder, mission_log_folder = _mission_folders()
        MISSION_CTX['mission_folder'] = mission_folder
        install_stdout_tee(os.path.join(mission_log_folder, "mission_log.txt"))
        MISSION_CTX['log_folder'] = mission_log_folder
        MISSION_CTX['summary_done'] = False
        with optional("[LOG] photos, configuration"):
            ML.log_folders(mission_log_folder, mission_folder)
            if P.SAVE_BLOCK_PHOTOS:
                photos.init(robot, mission_folder)
            ML.print_configuration()
            if getattr(robot, 'is_sim', False):  # ADD 26-11: which simulated world, in the mission log
                ML.run_sim_robot(robot)   # was printed only before the log file opened
                ML.run_sim_world(robot)

        command_client = robot.ensure_client(RobotCommandClient.default_service_name)
        robot.time_sync.wait_for_sync()
        ML.run_motors_powering_on()
        robot.power_on()
        assert robot.is_powered_on(), 'Robot power-on failed.'
        ML.run_motors_on()
        try:
            blocking_stand(command_client)

            # Battery: first reading, then at every loop turn (see battery.py).
            MISSION_CTX['battery'] = battery.BatteryMonitor(robot_state_client)
            MISSION_CTX['battery'].check("start")

            # Grids and local maps all come from Spot's cameras (no Velodyne).
            recordingInterface.clear_map()
            recordingInterface.start_recording()

            # Starting fiducial (see START_FIDUCIAL_ID): searched before creating wp_0, so that
            # it is in its snapshot and localization on the fiducial has something to find.
            fiducials = apriltags.find_fiducials(robot, robot_state_client,
                                                     wait_s=P.START_FIDUCIAL_WAIT_S,
                                                     fiducial_id=P.START_FIDUCIAL_ID)
            MISSION_CTX['start_fiducial'] = fiducials[0] if fiducials else None
            if fiducials:
                ML.starting_fiducial(fiducials, apriltags.describe_fiducial(fiducials[0]))
            else:
                ML.no_starting_fiducial()

            env = _mission_grid(options)
            start_row, start_col = env.start_cell
            recordingInterface.create_default_waypoint(cell_row=start_row, cell_col=start_col)
            if fiducials:
                recordingInterface.initialize_with_fiducial(robot_state_client, fiducials[0]['id'])

            # --- Gait for the whole mission ---
            # Empty: gait, step height and ground_mu_hint are chosen leg by leg based on the
            # terrain (see motion.select_mobility_params). To force a fixed profile
            # (for example in a test) a non-empty dict here is enough: CellAttempt uses it for all
            # legs and skips the automatic choice. Example:
            #   mobility_kwargs = dict(
            #       locomotion_hint=spot_command_pb2.HINT_CRAWL,
            #       ground_mu_hint=0.4,
            #       swing_height=spot_command_pb2.SWING_HEIGHT_HIGH
            #   )
            mobility_kwargs = {}

            # --- Starting pose, before building the graph: the lattice is relative to it ---
            x_boot, y_boot, z_boot, quat_boot = connection.getPosition(robot_state_client)
            yaw_boot = connection.yaw_of(quat_boot)
            env.set_origin(x_boot, y_boot, yaw_boot, start_row=start_row, start_col=start_col)
            set_mission_z0(robot_state_client, z_boot)

            # PRM nodes: the mission graph (see mission_prm.build_mission_prm). The power-on
            # point and the cell centres are graph nodes, with both methods. The EDGES are not
            # created here: there is no terrain or occupancy data yet. CellAttempt creates them
            # at the first scan (see mission_prm.rebuild_prm_edges).
            prm, gb_sampler, mission_lattice = mission_prm.build_mission_prm(env)
            MISSION_CTX['prm'] = prm  # for the end-of-mission summary (even if interrupted)

            verification_tracker = safe_frontier.ArcVerificationTracker(robot)
            MISSION_CTX['tracker'] = verification_tracker
            verification_tracker.start()

            recordingInterface.set_download_filepath(graph_folder)

            mission_class = GOAL_MODES[P.MISSION_GOALS]
            ML.run_config_goals()
            mission = mission_class(robot_state_client, command_client, recordingInterface, local_grid,
                                    global_grid, env, prm, gb_sampler, verification_tracker,
                                    mission_folder, mobility_kwargs)
            mission.explore()

            env.print_map()
            if attempt_common.battery_low():
                ML.battery_low_closure()
            x_final, y_final, _, _ = connection.getPosition(robot_state_client)
            final_row, final_col = env.get_cell_from_world(x_final, y_final)
            recordingInterface.create_default_waypoint(cell_row=final_row, cell_col=final_col)

            mission.final_scan()

            # Mission summary -- diagnostics only, to be read after the run.
            summary._emit_mission_summary_once()

            _close_mission(robot, robot_state_client, command_client, recordingInterface)
            if estop is not None:
                estop.release()
        except BaseException as exc:    # everything, on purpose: the emergency procedure, then up
            _emergency_shutdown(robot, command_client, recordingInterface, exc)
            raise


# =========================================================================
# Command line
# =========================================================================


def _parse_args(argv=None):
    """
    Command-line arguments. All optional: without arguments the mission uses the values
    of config.py (MISSION_GRID_ROWS, MISSION_GRID_COLS, MISSION_CELL_SIZE_M,
    MISSION_LATTICE_SPACING_M, MISSION_LATTICE_RINGS, MISSION_GRAPH_SAMPLING...).
    """
    p = argparse.ArgumentParser(description="Autonomous exploration mission with Spot")
    p.add_argument('--length', type=float, default=None, metavar='M',
                   help="length of the mission area in m, ahead of the robot at power-on "
                        f"(default {P.MISSION_GRID_COLS} x {P.MISSION_CELL_SIZE_M:g} m)")
    p.add_argument('--width', type=float, default=None, metavar='M',
                   help="width of the mission area in m, to the robot's left at power-on "
                        f"(default {P.MISSION_GRID_ROWS} x {P.MISSION_CELL_SIZE_M:g} m)")
    p.add_argument('--rows', type=int, default=None,
                   help=f"rows of cells, to the robot's left (default {P.MISSION_GRID_ROWS})")
    p.add_argument('--cols', type=int, default=None,
                   help=f"columns of cells, ahead of the robot (default {P.MISSION_GRID_COLS})")
    p.add_argument('--cell', type=float, default=None,
                   help=f"cell side in m (default {P.MISSION_CELL_SIZE_M:g})")
    p.add_argument('--start', default=None,
                   help=f"starting cell of the robot in the grid: {', '.join(cells.START_POSITIONS)}, "
                        f"or 'row,column' (default {P.MISSION_START_POSITION})")
    p.add_argument('--order', choices=cells.VISIT_ORDERS, default=None,
                   help=f"visiting order of the cells (default {P.MISSION_VISIT_ORDER})")
    p.add_argument('--goals', choices=tuple(GOAL_MODES), default=None,
                   help=f"where the goals come from: the next cell of the visit, the cheapest "
                        f"frontier node, or the points of a serpentine over the area with something "
                        f"left to see (default {P.MISSION_GOALS})")
    p.add_argument('--frontier-beyond', type=float, default=None, metavar='M',  # ADD 26-11
                   help="with --goals frontier: the goal up to M m beyond the frontier node, into the "
                        f"unseen (default {frontier.FRONTIER_BEYOND_M:g} = the frontier node itself; tried: 1.0)")
    p.add_argument('--plan-period', type=float, default=None, metavar='S',
                   help="seconds between two planning cycles (scan + plan) while walking "
                        f"(default {planning_cycle.PLAN_PERIOD_S:g}); the stop for no new plan follows it")
    p.add_argument('--spacing', type=float, default=None,
                   help=f"spacing between lattice nodes in m, rounded to cell/n; the edges "
                        f"stay >= {P.PRM_MIN_EDGE_M:g} m (default {P.MISSION_LATTICE_SPACING_M}; "
                        f"0 = suggested)")
    p.add_argument('--rings', default=None,
                   help=f"rings of linked neighbours, or 'all' (default {P.MISSION_LATTICE_RINGS})")
    p.add_argument('--graph', choices=graph_nodes.GRAPH_SAMPLINGS, default=None,
                   help=f"how the nodes are generated (default {P.MISSION_GRAPH_SAMPLING})")
    p.add_argument('--distribution', choices=graph_nodes.RANDOM_DISTRIBUTIONS, default=None,
                   help=f"random nodes: distribution (default {P.MISSION_RANDOM_DISTRIBUTION})")
    p.add_argument('--density', type=float, default=None,
                   help=f"random nodes: nodes per m2 (default {P.MISSION_RANDOM_DENSITY:g})")
    p.add_argument('--seed', type=int, default=None,
                   help="random nodes: seed, to repeat a graph (default: drawn at random, "
                        "written in the log)")
    p.add_argument('--min-edge', type=float, default=None,
                   help=f"minimum edge length in m (default {P.PRM_MIN_EDGE_M:g})")
    p.add_argument('--max-edge', type=float, default=None,
                   help=f"maximum edge length in m (default {P.PRM_MAX_EDGE_M:g})")
    p.add_argument('--sim', nargs='?', const='', default=os.environ.get('SPOT_SIM'), metavar='HOST:PORT',
                   help="run against a simulator (sim/isaac_spot_server.py or sim/kinematic_server.py) "
                        "instead of the robot; default address 127.0.0.1:8765, or the SPOT_SIM "
                        "variable. See sim/README_SIM.md")
    p.add_argument('--hostname', default=os.environ.get('SPOT_HOSTNAME', '192.168.80.3'),
                   help="robot address (default: SPOT_HOSTNAME, else 192.168.80.3, the robot's WiFi; "
                        "from the CORE I/O on board: 192.168.50.3)")
    p.add_argument('--no-estop', action='store_true',
                   help="do not register our software E-Stop: the one of the tablet stays. On the CORE "
                        "I/O our keepalive runs on board and would never expire when the WiFi drops")
    a = p.parse_args(argv)
    if a.rows is not None and a.rows < 1 or a.cols is not None and a.cols < 1:
        p.error("--rows and --cols must be at least 1")
    if a.cell is not None and a.cell <= 0:
        p.error("--cell must be positive")
    if (a.length is not None or a.width is not None) and (a.rows is not None or a.cols is not None):
        p.error("give the area either in metres (--length/--width) or in cells (--rows/--cols)")
    if a.length is not None and a.length <= 0 or a.width is not None and a.width <= 0:
        p.error("--length and --width must be positive")
    if a.start is not None:
        try:
            # Only the form here; main() checks that the cell is inside the grid.
            cells.start_cell_for(a.start, 10 ** 6, 10 ** 6)
        except ValueError as e:
            p.error(f"--start: {e}")
    if a.density is not None and a.density <= 0:
        p.error("--density must be positive")
    lo = P.PRM_MIN_EDGE_M if a.min_edge is None else a.min_edge
    hi = P.PRM_MAX_EDGE_M if a.max_edge is None else a.max_edge
    if lo <= 0 or hi < lo:
        p.error("0 < --min-edge <= --max-edge is required")
    return a


def main():
    args = _parse_args()
    if args.graph is not None:
        P.MISSION_GRAPH_SAMPLING = args.graph
    if args.distribution is not None:
        P.MISSION_RANDOM_DISTRIBUTION = args.distribution
    if args.density is not None:
        P.MISSION_RANDOM_DENSITY = float(args.density)
    if args.seed is not None:
        P.MISSION_RANDOM_SEED = int(args.seed)
    if args.min_edge is not None:
        P.PRM_MIN_EDGE_M = float(args.min_edge)
    if args.max_edge is not None:
        P.PRM_MAX_EDGE_M = float(args.max_edge)
    if args.spacing is not None:
        P.MISSION_LATTICE_SPACING_M = None if args.spacing <= 0 else float(args.spacing)
    if args.rings is not None:
        P.MISSION_LATTICE_RINGS = (None if str(args.rings).lower() in ('none', 'tutti', 'all', '-1')
                                 else int(args.rings))

    options = SimpleNamespace()
    options.grid_rows = args.rows
    options.grid_cols = args.cols
    options.grid_cell = args.cell
    options.length_m, options.width_m = args.length, args.width
    options.start_position = args.start
    if args.order is not None:
        P.MISSION_VISIT_ORDER = args.order
    if args.goals is not None:
        P.MISSION_GOALS = args.goals
    if args.frontier_beyond is not None:  # ADD 26-11
        if args.frontier_beyond < 0:
            sys.exit("--frontier-beyond must be 0 or more")
        frontier.FRONTIER_BEYOND_M = args.frontier_beyond
    if args.plan_period is not None:
        if args.plan_period <= 0:
            sys.exit("--plan-period must be more than 0")
        planning_cycle.PLAN_PERIOD_S = args.plan_period
    # Start and order are checked here, before connecting to the robot.
    _rows, _cols, _cell, _src = _grid_size(options, verbose=False)
    try:
        _start_cell(options, _rows, _cols)
        if P.MISSION_VISIT_ORDER not in cells.VISIT_ORDERS:
            raise ValueError(f"MISSION_VISIT_ORDER {P.MISSION_VISIT_ORDER!r} unknown: one of "
                             f"{cells.VISIT_ORDERS}")
    except ValueError as e:
        ML.run_config_grid_not_valid(e, _rows, _cols, _src)
        sys.exit(2)
    options.name = "easyWalk"
    options.hostname = args.hostname
    options.sim = args.sim          # None = the real robot at hostname
    options.no_estop = args.no_estop
    options.verbose = False
    options.recording_user_name = ""
    options.recording_session_name = ""
    options.download_filepath = os.getcwd()

    try:
        easy_walk(options)
        return True
    except motion.RobotFallenError as exc:
        ML.fall(exc)
        return False
    except Exception as exc:            # the outermost level: the emergency already ran, report and exit
        logger = bosdyn.client.util.get_logger()
        logger.error('The mission was interrupted by an exception: %r', exc)
        ML.mission_exception(exc, traceback.format_exc())
        return False
    finally:
        summary._emit_mission_summary_once()
        remove_stdout_tee()


if __name__ == '__main__':
    if not main():
        sys.exit(1)
