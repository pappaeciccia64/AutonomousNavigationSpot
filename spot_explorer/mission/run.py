"""Mission start-up and shutdown, emergency shutdown, command line (see run_mission.py)."""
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
from spot_explorer.mission import area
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
GOAL_MODES = {'serpentine': serpentine.SerpentineMission, 'frontier': frontier.FrontierMission}


def _mission_area(options):
    """The mission area (area.MissionArea): --length/--width and --start, else config.
    ValueError if not valid."""
    length = getattr(options, 'length_m', None)
    width = getattr(options, 'width_m', None)
    start = getattr(options, 'start_position', None)
    source = ", ".join(f"{what} from {'the arguments' if v is not None else 'config'}"
                       for what, v in (("length", length), ("width", width), ("start", start)))
    env = area.MissionArea.for_start(P.MISSION_LENGTH_M if length is None else length,
                                     P.MISSION_WIDTH_M if width is None else width,
                                     P.MISSION_START_POSITION if start is None else start)
    return env, source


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
    """The whole mission: robot and GraphNav start-up, graph, exploration (Mission), final scan, summary, return to the start and power-off."""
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

            env, _area_source = _mission_area(options)
            ML.mission_area(env, _area_source)
            # test_replay reads the [CONFIG] Graph line (see missionLog.mission_graph_config).
            ML.mission_graph_config()
            recordingInterface.create_default_waypoint()
            if fiducials:
                recordingInterface.initialize_with_fiducial(robot_state_client, fiducials[0]['id'])

            # --- Gait for the whole mission ---
            # Empty: gait, step height and ground_mu_hint are chosen leg by leg based on the
            # terrain (see motion.select_mobility_params). To force a fixed profile
            # (for example in a test) a non-empty dict here is enough: GoalAttempt uses it for all
            # legs and skips the automatic choice. Example:
            #   mobility_kwargs = dict(
            #       locomotion_hint=spot_command_pb2.HINT_CRAWL,
            #       ground_mu_hint=0.4,
            #       swing_height=spot_command_pb2.SWING_HEIGHT_HIGH
            #   )
            mobility_kwargs = {}

            # --- Starting pose, before building the graph: the area is fixed on it ---
            x_boot, y_boot, z_boot, quat_boot = connection.getPosition(robot_state_client)
            yaw_boot = connection.yaw_of(quat_boot)
            env.set_origin(x_boot, y_boot, yaw_boot)
            ML.mission_area_origin(env)
            set_mission_z0(robot_state_client, z_boot)

            # PRM nodes: the mission graph (see mission_prm.build_mission_prm). The points of the
            # area (the power-on point is one of them) are graph nodes. The EDGES are not
            # created here: there is no terrain or occupancy data yet. GoalAttempt creates them
            # at the first scan (see mission_prm.rebuild_prm_edges).
            prm = mission_prm.build_mission_prm(env)
            MISSION_CTX['prm'] = prm  # for the end-of-mission summary (even if interrupted)

            verification_tracker = safe_frontier.ArcVerificationTracker(robot)
            MISSION_CTX['tracker'] = verification_tracker
            verification_tracker.start()

            recordingInterface.set_download_filepath(graph_folder)

            mission_class = GOAL_MODES[P.MISSION_GOALS]
            ML.run_config_goals()
            mission = mission_class(robot_state_client, command_client, recordingInterface, local_grid,
                                    global_grid, env, prm, verification_tracker,
                                    mission_folder, mobility_kwargs)
            mission.explore()

            if attempt_common.battery_low():
                ML.battery_low_closure()
            recordingInterface.create_default_waypoint()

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
    of config.py (MISSION_LENGTH_M, MISSION_WIDTH_M, MISSION_START_POSITION, MISSION_GOALS,
    MISSION_RANDOM_*...).
    """
    p = argparse.ArgumentParser(description="Autonomous exploration mission with Spot")
    p.add_argument('--length', type=float, default=None, metavar='M',
                   help=f"length of the mission area in m, ahead of the robot at power-on (default {P.MISSION_LENGTH_M:g})")
    p.add_argument('--width', type=float, default=None, metavar='M',
                   help=f"width of the mission area in m, to the robot's left at power-on (default {P.MISSION_WIDTH_M:g})")
    p.add_argument('--start', default=None,
                   help=f"where the robot stands in the area: {', '.join(area.START_POSITIONS)} "
                        f"(default {P.MISSION_START_POSITION})")
    p.add_argument('--goals', choices=tuple(GOAL_MODES), default=None,
                   help=f"where the goals come from: the points of a serpentine over the area with "
                        f"something left to see, or the cheapest frontier node (default {P.MISSION_GOALS})")
    p.add_argument('--frontier-beyond', type=float, default=None, metavar='M',  # ADD 26-11
                   help="with --goals frontier: the goal up to M m beyond the frontier node, into the "
                        f"unseen (default {frontier.FRONTIER_BEYOND_M:g} = the frontier node itself; tried: 1.0)")
    p.add_argument('--seen-range', type=float, default=None, metavar='M',
                   help="what counts as seen for coverage, serpentine and frontier: only the cells "
                        "observed at most M m from the robot (default: config.SEEN_RANGE_M, "
                        f"{'the whole scan window' if P.SEEN_RANGE_M is None else f'{P.SEEN_RANGE_M:g} m'})")
    p.add_argument('--plan-period', type=float, default=None, metavar='S',
                   help="seconds between two planning cycles (scan + plan) while walking "
                        f"(default {planning_cycle.PLAN_PERIOD_S:g}); the stop for no new plan follows it")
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
    if a.length is not None and a.length <= 0 or a.width is not None and a.width <= 0:
        p.error("--length and --width must be positive")
    if a.start is not None:
        try:
            area.start_name(a.start)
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

    options = SimpleNamespace()
    options.length_m, options.width_m = args.length, args.width
    options.start_position = args.start
    if args.goals is not None:
        P.MISSION_GOALS = args.goals
    if args.frontier_beyond is not None:  # ADD 26-11
        if args.frontier_beyond < 0:
            sys.exit("--frontier-beyond must be 0 or more")
        frontier.FRONTIER_BEYOND_M = args.frontier_beyond
    if args.seen_range is not None:
        if args.seen_range <= 0:
            sys.exit("--seen-range must be more than 0")
        P.SEEN_RANGE_M = args.seen_range
    if args.plan_period is not None:
        if args.plan_period <= 0:
            sys.exit("--plan-period must be more than 0")
        planning_cycle.PLAN_PERIOD_S = args.plan_period
    # The area is checked here, before connecting to the robot.
    try:
        _mission_area(options)
    except ValueError as e:
        ML.run_config_area_not_valid(e)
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
