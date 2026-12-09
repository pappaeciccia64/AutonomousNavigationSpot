"""Mission start-up and shutdown, emergency shutdown, command line (see run_mission.py)."""
import argparse
import contextlib
import os
import sys
import time
import traceback
from datetime import datetime
from types import SimpleNamespace

import bosdyn.client.lease
from bosdyn.client.robot_command import RobotCommandBuilder, RobotCommandClient, blocking_stand

from spot_explorer import REPO_ROOT
from spot_explorer import config as P
from spot_explorer import missionLog as ML
from spot_explorer.graphnav import apriltags, map_recording, map_shortcuts, navigation
from spot_explorer.mission import (area, attempt_common, frontier, mission_prm, planning_cycle,
                                   serpentine, summary)
from spot_explorer.perception import global_maps, spot_grid
from spot_explorer.planning import graph_nodes, safe_frontier
from spot_explorer.records import (MISSION_CTX, MISSION_STATS, install_stdout_tee, remove_stdout_tee,
                                   set_mission_z0)
from spot_explorer.robot import battery, connection, motion, photos
from spot_explorer.robot.errors import ROBOT_ERRORS, optional

# Where MissionMap/, MissionLogs/ and graph/ are created: the repository, or the folder in the
# variable SPOT_DATA_ROOT (tools/sim_missions.sh: the simulated missions apart from the real
# ones). The tests move it to a temporary folder.
DATA_ROOT = os.environ.get('SPOT_DATA_ROOT') or REPO_ROOT

# Where the goals come from (--goals, config.MISSION_GOALS): the mission class of each mode.
GOAL_MODES = {'serpentine': serpentine.SerpentineMission, 'frontier': frontier.FrontierMission}


def _sit_and_power_off(robot, command_client):
    """Sit the robot down (the command has 20 s, 3 s are waited) and power off the motors."""
    command_client.robot_command(RobotCommandBuilder.synchro_sit_command(), end_time_secs=time.time() + 20)
    time.sleep(3)
    robot.power_off(cut_immediately=False)


def _emergency_shutdown(robot, command_client, recordingInterface, exc):
    """
    Mission interrupted (exception or Ctrl+C) with the robot powered and the lease still
    held: stop it, sit it down and power off the motors, then download the GraphNav map,
    which lives only on the robot and would be erased at the start of the next mission.
    Otherwise the robot would stand until the software E-Stop, no longer renewed, cut the
    power (~9 s), and the map would be lost. If the robot has fallen it is not sat down
    (it is already on the ground). Each step is tried on its own: never raises from here.

    The only place in the mission that catches every error, on purpose: whatever went wrong
    (a bug included, or a second Ctrl+C), each step that makes the robot safe and keeps the
    map must still be tried.
    """
    fallen = isinstance(exc, motion.RobotFallenError)
    ML.emergency_start(exc, fallen)
    if not fallen:
        try:
            motion.stop_robot(command_client, reason="mission interrupted")
            _sit_and_power_off(robot, command_client)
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


def _mission_area(options):
    """The mission area (area.MissionArea): --length/--width and --start, else config.
    ValueError if not valid."""
    length, width, start = options.length_m, options.width_m, options.start_position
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
    t_close = {}
    t = time.perf_counter()
    try:
        wp0_id = next((w.id for w in recordingInterface._get_graph(force_refresh=True).waypoints
                        if w.annotations.name == "wp_0"), None)
        xy_end = connection.getPosition(robot_state_client)[:2]
    except ROBOT_ERRORS as e:
        ML.run_closure_positions_not_readable(e)
        wp0_id, xy_end = None, None
    map_shortcuts.graphnav_add_shortcuts(recordingInterface, "before the return to wp_0",
                                         map_edges=True, target_wp_id=wp0_id, robot_xy=xy_end)
    recordingInterface.auto_close_loops(True, False)
    recordingInterface.stop_recording()
    # Spot's loop closure only once, before anchoring: its edges, verified on the scans,
    # correct the drift of the downloaded map and shorten the return
    # (see GRAPHNAV_SDK_LOOP_BUDGET_FINAL_S).
    map_shortcuts.graphnav_add_shortcuts(recordingInterface, "map closure", map_edges=False,
                                         loop_closure_s=P.GRAPHNAV_SDK_LOOP_BUDGET_FINAL_S)
    recordingInterface.optimize_anchoring()
    t_close['map closure and anchoring'] = time.perf_counter() - t

    t = time.perf_counter()
    monitor = MISSION_CTX.get('battery')
    if monitor is not None:
        monitor.check("start of the return to wp_0")
    pct0 = MISSION_STATS.get('battery_last_pct')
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
    t_close['return to wp_0'] = time.perf_counter() - t
    if monitor is not None:
        monitor.check("end of the return to wp_0")
        pct1 = MISSION_STATS.get('battery_last_pct')
        if pct0 is not None and pct1 is not None:
            # What the return costs: used to tune BATTERY_RETURN_PCT.
            MISSION_STATS['battery_wp0_return_pct'] = round(pct0 - pct1, 1)
            ML.wp0_return_battery(pct0, pct1, t_close['return to wp_0'])

    t = time.perf_counter()
    _sit_and_power_off(robot, command_client)
    t_close['sit and power off'] = time.perf_counter() - t

    t = time.perf_counter()
    recordingInterface.download_full_graph()
    t_close['map download'] = time.perf_counter() - t

    ML.closure_timing(t_close)


def run_one_mission(options):
    """The whole mission: robot and GraphNav start-up, graph, exploration (Mission), final scan,
    summary, return to the start and power-off."""
    robot, lease_client, robot_state_client, client_metadata = connection.setLogInfo(options)
    if options.no_estop:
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
        # The GraphNav map goes to the mission folder from now on, also when an emergency in the
        # start-up downloads it (before, the folder was set after the graph: the map of an early
        # emergency went to the current folder).
        recordingInterface.set_download_filepath(graph_folder)
        MISSION_CTX['mission_folder'] = mission_folder
        install_stdout_tee(os.path.join(mission_log_folder, "mission_log.txt"))
        MISSION_CTX['log_folder'] = mission_log_folder
        MISSION_CTX['summary_done'] = False
        with optional("[LOG] photos, configuration"):
            ML.log_folders(mission_log_folder, mission_folder)
            if P.SAVE_BLOCK_PHOTOS:
                photos.init(robot, mission_folder)
            ML.print_configuration()
            if getattr(robot, 'is_sim', False):  # which simulated world, in the mission log
                ML.run_sim_robot(robot)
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

            env, area_source = _mission_area(options)
            ML.mission_area(env, area_source)
            # test_replay reads the [CONFIG] Graph line (see missionLog.mission_graph_config).
            ML.mission_graph_config()
            recordingInterface.create_default_waypoint()
            if fiducials:
                recordingInterface.initialize_with_fiducial(robot_state_client, fiducials[0]['id'])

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

            verification_tracker = safe_frontier.ArcVerificationTracker()
            MISSION_CTX['tracker'] = verification_tracker
            verification_tracker.start()

            mission_class = GOAL_MODES[P.MISSION_GOALS]
            ML.run_config_goals()
            mission = mission_class(robot_state_client, command_client, recordingInterface, local_grid,
                                    global_grid, env, prm, verification_tracker,
                                    mission_folder)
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
    p.add_argument('--frontier-side', choices=frontier.FRONTIER_SIDES, default=None,
                   help="with --goals frontier: the frontier node on the seen side (seen free, next to "
                        "the unseen) or on the unseen side (never seen, next to a node seen free) "
                        f"(default {frontier.FRONTIER_SIDE})")
    p.add_argument('--frontier-beyond', type=float, default=None, metavar='M',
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
    if a.frontier_beyond is not None and a.frontier_beyond < 0:
        p.error("--frontier-beyond must be 0 or more")
    if a.seen_range is not None and a.seen_range <= 0:
        p.error("--seen-range must be more than 0")
    if a.plan_period is not None and a.plan_period <= 0:
        p.error("--plan-period must be more than 0")
    lo = P.PRM_MIN_EDGE_M if a.min_edge is None else a.min_edge
    hi = P.PRM_MAX_EDGE_M if a.max_edge is None else a.max_edge
    if lo <= 0 or hi < lo:
        p.error("0 < --min-edge <= --max-edge is required")
    return a


# The arguments that replace a value of the code for this mission: argument -> (module, name).
ARGUMENT_VALUES = {'distribution': (P, 'MISSION_RANDOM_DISTRIBUTION'),
                   'density': (P, 'MISSION_RANDOM_DENSITY'),
                   'seed': (P, 'MISSION_RANDOM_SEED'),
                   'min_edge': (P, 'PRM_MIN_EDGE_M'),
                   'max_edge': (P, 'PRM_MAX_EDGE_M'),
                   'goals': (P, 'MISSION_GOALS'),
                   'seen_range': (P, 'SEEN_RANGE_M'),
                   'frontier_side': (frontier, 'FRONTIER_SIDE'),
                   'frontier_beyond': (frontier, 'FRONTIER_BEYOND_M'),
                   'plan_period': (planning_cycle, 'PLAN_PERIOD_S')}


def main():
    args = _parse_args()
    for arg, (module, name) in ARGUMENT_VALUES.items():
        if getattr(args, arg) is not None:
            setattr(module, name, getattr(args, arg))

    options = SimpleNamespace()
    options.length_m, options.width_m = args.length, args.width
    options.start_position = args.start
    # The area is checked here, before connecting to the robot.
    try:
        _mission_area(options)
    except ValueError as e:
        ML.run_config_area_not_valid(e)
        sys.exit(2)
    options.name = "spot_explorer"
    options.hostname = args.hostname
    options.sim = args.sim          # None = the real robot at hostname
    options.no_estop = args.no_estop
    options.verbose = False
    options.recording_user_name = ""
    options.recording_session_name = ""
    options.download_filepath = os.getcwd()

    try:
        run_one_mission(options)
        return True
    except motion.RobotFallenError as exc:
        ML.fall(exc)
        return False
    except Exception as exc:            # the outermost level: the emergency already ran, report and exit
        ML.mission_exception(exc, traceback.format_exc())
        return False
    finally:
        summary._emit_mission_summary_once()
        remove_stdout_tee()


if __name__ == '__main__':
    sys.exit(0 if main() else 1)
