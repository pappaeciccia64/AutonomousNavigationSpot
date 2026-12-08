"""
The fake world of the long tests: a robot that walks the real commands in a synthetic world,
its local grid, a fake GraphNav, and a whole fake mission (run_mission: the real run.main()).

What is fake: the robot (RTSpot: fake_spot.FakeSpot on the real-time clock, walking the
trajectories of the cruise), the local grid (128 x 128 window of 3 cm following the robot,
obstacle_distance computed from the world, ghost cells in the corners as in the real data), the
planning thread's host (PlanTracker: the planning mode of the real tracker), falls, GraphNav
(an in-memory graph: waypoints where the robot is, navigate_to puts the robot on the waypoint,
localization = the nearest waypoint), the robot's clients (login, E-Stop, lease). Everything
else is the real code.

Used by test_e2e_loop (one attempt), test_mission (whole missions), test_coverage,
test_frontier, test_any_goal, test_cruise. Importing it applies the patches below (only the
boundaries with the robot).
"""
import atexit
import contextlib
import io
import logging
import os
import shutil
import sys
import tempfile
import threading
import time
import traceback
from types import SimpleNamespace as NS

import numpy as np
from scipy.ndimage import distance_transform_edt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import bosdyn.client.lease                                                   # noqa: E402
from bosdyn.api import world_object_pb2                                      # noqa: E402
from bosdyn.api.graph_nav import graph_nav_pb2, map_pb2, map_processing_pb2, recording_pb2  # noqa: E402
from bosdyn.client.exceptions import RpcError                                # noqa: E402
from bosdyn.client.frame_helpers import BODY_FRAME_NAME                      # noqa: E402
from bosdyn.client.graph_nav import GraphNavServiceResponseError             # noqa: E402
from bosdyn.client.math_helpers import Quat, SE3Pose                         # noqa: E402
from bosdyn.client.recording import NotRecordingError                        # noqa: E402

from fake_spot import FakeSpot                                               # noqa: E402
from spot_explorer import records                                            # noqa: E402
from spot_explorer.graphnav import map_recording                             # noqa: E402
from spot_explorer import config as P                                        # noqa: E402
from spot_explorer.mission import area, attempt_common, attempt_cruise, attempt_scan, goal_attempt, planning_cycle, travel  # noqa: E402
from spot_explorer.mission import run as mission_run                         # noqa: E402
from spot_explorer.perception import low_obstacles, spot_grid                # noqa: E402
from spot_explorer.planning import mission_graph, roadmap, safe_frontier     # noqa: E402
from spot_explorer.robot import connection, motion                           # noqa: E402

CS, N, W = 0.03, 128, 400          # cell, grid window (cells), world side (cells): 12 x 12 m


# ---------------------------------------------------------------------------------------
# The world and the robot
# ---------------------------------------------------------------------------------------
class World:
    """Rectangles (x0, x1, y0, y1) of obstacles in a 12 x 12 m world; `dynamic` is one more
    that appears during a move (set it, then _recompute)."""

    def __init__(self, rects, ghosts=True):
        self.occ = np.zeros((W, W), bool)
        wx = (np.arange(W) + 0.5) * CS
        WX, WY = np.meshgrid(wx, wx)
        for x0, x1, y0, y1 in rects:
            self.occ |= (WX >= x0) & (WX <= x1) & (WY >= y0) & (WY <= y1)
        self.dynamic = None
        self.ghosts = ghosts
        self._recompute()

    def _recompute(self):
        occ = self.occ.copy()
        if self.dynamic is not None:
            x0, x1, y0, y1 = self.dynamic
            wx = (np.arange(W) + 0.5) * CS
            WX, WY = np.meshgrid(wx, wx)
            occ |= (WX >= x0) & (WX <= x1) & (WY >= y0) & (WY <= y1)
        self.occ_now = occ
        self.od = distance_transform_edt(~occ) * CS if occ.any() else np.full((W, W), 9.0)
        # SIGNED distance inside obstacles, like Spot's real layer (mission 08-10 16:35: 22% of
        # the cells negative, down to below -0.5 m): the rotation check sees how far the body
        # would go into the wall.
        if occ.any():
            self.od[occ] = -(distance_transform_edt(occ) * CS)[occ]

    def od_at(self, x, y):
        r, c = int(y / CS), int(x / CS)
        return self.od[r, c] if 0 <= r < W and 0 <= c < W else 9.0


class Robot:
    def __init__(self, x, y, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw
        self.min_clear = np.inf          # closest approach of the centre to an obstacle
        self.track = [(x, y)]


WORLD, ROBOT = None, None


def quat(yaw):
    return NS(w=np.cos(yaw / 2), x=0.0, y=0.0, z=np.sin(yaw / 2))


def window():
    """The local grid around the robot: points, obstacle distance, terrain, valid, snapshot."""
    c0 = int(np.floor(ROBOT.x / CS)) - N // 2
    r0 = int(np.floor(ROBOT.y / CS)) - N // 2
    rr, cc = np.mgrid[0:N, 0:N]
    wr, wc = rr + r0, cc + c0
    ok = (wr >= 0) & (wr < W) & (wc >= 0) & (wc < W)
    od = np.full((N, N), 9.0)
    od[ok] = WORLD.od[wr[ok], wc[ok]]
    terr = -3.23 + np.random.default_rng(int(ROBOT.x * 1000) % 99991).normal(0, 0.004, (N, N))
    if WORLD.ghosts:
        terr[108:, 120:] = -0.00052261
        terr[:12, :10] = -0.00052261
    ox, oy = c0 * CS, r0 * CS
    xs = ox + (np.arange(N) + 0.5) * CS
    ys = oy + (np.arange(N) + 0.5) * CS
    X, Y = np.meshgrid(xs, ys)
    pts = np.stack([X.ravel(), Y.ravel(), np.full(N * N, -3.23)], axis=1)
    snapshot = NS(robot=(ROBOT.x, ROBOT.y, ROBOT.yaw), origin=(ox, oy))
    return pts, od.ravel(), terr.astype(np.float32).ravel(), np.ones(N * N, np.float32), snapshot


def fake_get_a_tform_b(snapshot, a, b):
    if b == BODY_FRAME_NAME:
        x, y, yaw = snapshot.robot
        return NS(position=NS(x=x, y=y, z=-2.7), rotation=quat(yaw))
    ox, oy = snapshot.origin
    return NS(position=NS(x=ox, y=oy, z=0.0), rotation=quat(0.0))


class FakeLocalGrid(spot_grid.LocalGrid):
    def __init__(self):
        self.footprint_correction_pending = True
        self.last_ground_filter = {'ground_z': None, 'n_above': 0, 'max_above': 0.0,
                                   'source': '', 'n_ref': 0}
        self.local_grid_client = None
        self.rejected_scans = 0

    def return_local_grid(self, layers, robot_state_client=None, max_attempts=3, timeout=None):
        pts, od, terr, valid, snap = window()
        data = {'obstacle_distance': {'pts': pts, 'values': od},
                'terrain': {'values': terr, 'raw_zero': float(np.float32(-0.00052261)), 'scale': 0.001},
                'terrain_valid': {'values': valid}}
        proto = NS(local_grid=NS(extent=NS(num_cells_x=N, num_cells_y=N, cell_size=CS),
                                 transforms_snapshot=snap, frame_name_local_grid_data="grid"))
        return data, proto, None

    def extra_layers(self, names):
        # Like spot_grid.LocalGrid.extra_layers: a fake layer to check the saving; 'no_step' is
        # missing on purpose (an absent layer must not stop anything).
        if 'intensity' not in names:
            return {}
        return {'intensity': dict(values=np.full((N, N), 7.0, np.float32),
                                  origin=np.array([ROBOT.x - N * CS / 2, ROBOT.y - N * CS / 2]),
                                  cell=CS)}


# ---------------------------------------------------------------------------------------
# Falls and the moves outside the cruise
# ---------------------------------------------------------------------------------------
FALL = {'armed': False, 'fallen': False, 'recoverable': True, 'where': None}


def fake_check_fall(rsc):
    return dict(fallen=FALL['fallen'], reason="fall fault (test)" if FALL['fallen'] else "",
                roll=80.0 if FALL['fallen'] else 0.0, pitch=0.0, x=ROBOT.x, y=ROBOT.y,
                fall_faults=[1] if FALL['fallen'] else [], clearable=[1] if FALL['fallen'] else [],
                unclearable=[], motors_on=True, standing=not FALL['fallen'])


def fake_recover(cc, rsc, status=None):
    if not FALL['fallen']:
        return True
    if not FALL['recoverable']:
        raise motion.RobotFallenError("test: the robot does not get up by itself")
    FALL['fallen'] = False
    return True


def fake_move_no_turn(tx, ty, frame, cc, rsc, **kw):
    """The retreat after a fall (recovery.retreat_along_traveled_path): straight to the point."""
    sx, sy = ROBOT.x, ROBOT.y
    ROBOT.x, ROBOT.y = tx, ty
    ROBOT.track.append((tx, ty))
    return True, float(np.hypot(tx - sx, ty - sy))


class _NoTilt:
    samples = []

    def __init__(self, *a): pass
    def start(self): pass

    def stop(self):
        return dict(roll_start=0, pitch_start=0, roll_end=0, pitch_end=0, roll_peak_abs=0,
                    pitch_peak_abs=0, samples=0, errors=0)


# ---- patches: only the boundaries with the robot ----------------------------------------
for _m in (attempt_scan, planning_cycle, spot_grid):
    if hasattr(_m, 'get_a_tform_b'):
        _m.get_a_tform_b = fake_get_a_tform_b
connection.getPosition = lambda rsc: (ROBOT.x, ROBOT.y, -2.7, quat(ROBOT.yaw))
motion.move_to_world_point_without_turning = fake_move_no_turn
motion.check_fall = fake_check_fall
motion.recover_from_fall = fake_recover
attempt_cruise.BodyTiltRecorder = records.BodyTiltRecorder = _NoTilt
# The fake sensor sees through the obstacles: from nearby a goal counts as "all seen" at once
# and would be done before walking. In the fake world nothing counts as seen
# (attempt_common.goal_seen_fraction); a test about that rule puts REAL_GOAL_SEEN_FRACTION
# back for itself.
REAL_GOAL_SEEN_FRACTION = attempt_common.goal_seen_fraction
attempt_common.goal_seen_fraction = lambda *a, **k: None


# ---------------------------------------------------------------------------------------
# The robot that walks, and the planning thread
# ---------------------------------------------------------------------------------------
REAL_TRACKER = safe_frontier.ArcVerificationTracker


class PlanTracker:
    """The planning thread of the cruise: the planning mode of the real tracker, its thread
    started at once (the mission starts it at power-on)."""
    _T = REAL_TRACKER

    def __init__(self):
        self._lock, self._cycle_lock = threading.Lock(), threading.Lock()
        self._plan_cond = threading.Condition(self._lock)
        self._job, self._plan, self._plan_version, self._job_period_s = None, None, 0, 0.4
        self._running, self.error = True, None
        threading.Thread(target=self._loop, daemon=True).start()

    start_planning, stop_planning, get_plan, wait_plan, _planning_cycle, raise_if_failed, _fail = (
        _T.start_planning, _T.stop_planning, _T.get_plan, _T.wait_plan, _T._planning_cycle,
        _T.raise_if_failed, _T._fail)

    def start(self):
        pass

    def stop(self):
        self._running = False

    def _loop(self):
        while self._running:
            with self._lock:
                job, period = self._job, self._job_period_s
            if job is not None:
                self._planning_cycle(job, period)
            else:
                time.sleep(0.05)


class RTSpot(FakeSpot):
    """Real-time clock; pose shared with ROBOT (the retreat after a fall moves ROBOT through
    fake_move_no_turn). on_step(x, y) is called at every step while a trajectory runs (an
    obstacle appearing, a fall); track gets (x, y, time, yaw) of every step."""

    def __init__(self, on_step=None, track=None):
        super().__init__(ROBOT.x, ROBOT.y, ROBOT.yaw, blocked=lambda x, y: WORLD.od_at(x, y) < 0.10)
        self._t, self._l, self.on_step, self.rt_track = time.time(), threading.RLock(), on_step, track

    def _walking(self):
        c = self._cmds.get(self._active)
        return c is not None and c['points'] is not None and c['status'] == 1

    def _sync(self):
        """While a trajectory runs the fake Spot moves the robot; otherwise the robot is where
        the last move left it."""
        with self._l:
            now = time.time()
            if self._walking():
                self.advance(now - self._t)
                ROBOT.x, ROBOT.y, ROBOT.yaw = self.x, self.y, self.yaw
                ROBOT.track.append((self.x, self.y))
                ROBOT.min_clear = min(ROBOT.min_clear, WORLD.od_at(self.x, self.y))
                if self.rt_track is not None:
                    self.rt_track.append((self.x, self.y, now, self.yaw))
                if self.on_step is not None:
                    self.on_step(self.x, self.y)
            else:
                self.x, self.y, self.yaw = ROBOT.x, ROBOT.y, ROBOT.yaw
            self._t = now

    def robot_command(self, command=None, end_time_secs=None, lease=None, **kw):
        with self._l:
            self._sync()
            return super().robot_command(command, end_time_secs, lease)

    def robot_command_feedback(self, cid):
        self._sync()
        return super().robot_command_feedback(cid)

    def get_robot_state(self):
        self._sync()
        return super().get_robot_state()


# ---------------------------------------------------------------------------------------
# The graph and the goals of the attempts without the mission (test_e2e_loop, test_cruise,
# test_any_goal)
# ---------------------------------------------------------------------------------------
def world_graph(density=5.0, seed=1):
    """The mission graph over the whole world (area frame = world frame), random nodes as in
    the mission, and its PRM without edges: (env, prm)."""
    env = area.MissionArea(0.3, W * CS - 0.3, 0.3, W * CS - 0.3)
    env.set_origin(0.0, 0.0, 0.0)
    mg = mission_graph.build_mission_graph(env, verbose=False, distribution='poisson',
                                           density_per_m2=density, seed=seed)
    prm = roadmap.PRM(min_edge_length=P.PRM_MIN_EDGE_M, max_edge_length=mg.reach_m,
                      connection_radius=P.PRM_CONNECTION_RADIUS_M)
    prm.mission_graph = mg
    mg.into_prm(prm)
    return env, prm


class GoalList:
    """A goal source (as the serpentine's, env.state.goal_rules) on a list of points, in order:
    choose gives the first one not done nor refused; done/refuse mark the point nearest to
    (x, y). An empty list: no next goal (a single attempt). goal_area: a disc of 1 m around
    the point, as the serpentine points."""
    NEAR_M = 0.7

    def __init__(self, points):
        self.points = [tuple(map(float, p)) for p in points]
        self.done_pts, self.refused_pts = [], []

    def _mark(self, x, y, into):
        left = [p for p in self.points if p not in self.done_pts and p not in self.refused_pts]
        if left:
            p = min(left, key=lambda q: np.hypot(q[0] - x, q[1] - y))
            if np.hypot(p[0] - x, p[1] - y) <= self.NEAR_M:
                into.append(p)

    def done(self, x, y):
        self._mark(x, y, self.done_pts)

    def refuse(self, x, y):
        self._mark(x, y, self.refused_pts)

    def choose(self, robot_xy, global_map=None, exclude=(), start_node=None):
        for p in self.points:
            if p in self.done_pts or p in self.refused_pts:
                continue
            if any(np.hypot(p[0] - e[0], p[1] - e[1]) <= self.NEAR_M for e in exclude):
                continue
            return travel.Choice(np.hypot(p[0] - robot_xy[0], p[1] - robot_xy[1]), None, p)
        return None

    def goal_area(self, x, y):
        return x, y, 1.0


def goal_scenario(rects, start, rules, folder, track, graph=None, on_step=None):
    """The attempts towards the goals of rules (GoalList) in the world of rects, the robot at
    start (x, y, yaw), as the mission makes them: the goal source gives the next one, also while
    walking (the cruise goes on through the goals). The real planning thread, the fake Spot in
    real time (its steps (x, y, time, yaw) into track; on_step(x, y) at every step, see RTSpot).
    graph: (env, prm) of world_graph, made here if None. Returns (results of the attempts, the traceback of an exception or None)."""
    global WORLD, ROBOT
    WORLD, ROBOT = World(rects), Robot(*start)
    safe_frontier.OBSTACLE_HISTORY.reset()
    low_obstacles.HISTORY.reset()
    for k in list(records.MISSION_STATS):
        if k.startswith('cruise'):
            del records.MISSION_STATS[k]
    env, prm = graph or world_graph()
    env.state.goal_rules = rules
    spot, tracker = RTSpot(on_step=on_step, track=track), PlanTracker()
    gg = NS(global_occupancy_map=None, global_terrain_map=None)
    oks, err = [], None
    try:
        for k in range(2 * len(rules.points)):
            choice = rules.choose((ROBOT.x, ROBOT.y))
            if choice is None:
                break
            a = goal_attempt.GoalAttempt(FakeLocalGrid(), gg, spot, spot, env, choice.node_xy, prm,
                                         mission_folder=folder, iteration=k, verification_tracker=tracker)
            ok = bool(a.run())
            oks.append(ok)
            (rules.done if ok else rules.refuse)(a.target_x, a.target_y)
        attempt_cruise.stop_if_moving(env, "end of the scenario")
    except Exception:
        err = traceback.format_exc()
    tracker.stop()
    planning_cycle.BUNDLE_SAVER.drain()
    records.VIS_EXECUTOR.submit(lambda: None).result()
    return oks, err


def random_world(seed, width, height):
    """Random boxes in a width x height (m) area, the start corner (2.2 m) kept free."""
    rng = np.random.default_rng(seed)
    boxes = []
    while len(boxes) < rng.integers(6, 10):
        sx, sy = rng.uniform(0.4, 1.2, 2)
        x0, y0 = rng.uniform(0, width - sx), rng.uniform(0, height - sy)
        if x0 < 2.2 and y0 < 2.2:
            continue
        boxes.append((float(x0), float(x0 + sx), float(y0), float(y0 + sy)))
    return boxes


# ---------------------------------------------------------------------------------------
# Fake GraphNav and robot, for the whole mission
# ---------------------------------------------------------------------------------------
# The mission area: 9 x 9 m, the robot 1.5 m inside its back and right borders.
LENGTH, WIDTH = 9.0, 9.0
START = (1.5, 1.5, 0.0)
_CLOSED = [(6.1, 9.0, 6.0, 6.2), (6.1, 6.3, 6.0, 9.0), (8.8, 9.0, 6.0, 9.0), (6.1, 9.0, 8.8, 9.0)]
WORLDS = {
    # a wall, a 2.7 x 2.6 m room closed on every side, a box in the middle
    'A': [(5.9, 6.1, 0.0, 3.0)] + _CLOSED + [(4.2, 4.8, 4.2, 4.8)],
    # the longer wall and one more obstacle
    'B': [(5.9, 6.1, 0.0, 4.6)] + _CLOSED + [(4.2, 4.8, 4.2, 4.8), (7.0, 7.4, 3.6, 5.4)],
}
# Fiducial of the current world: (ID, x, y), None = none.
FIDUCIAL_TAG = None
# Every fake mission writes its data under one temporary folder, removed at the end (~35 MB each).
RUN_DIR = tempfile.mkdtemp(prefix="fake_missions_")
atexit.register(shutil.rmtree, RUN_DIR, ignore_errors=True)


class FakeGraphNav:
    """Recording + GraphNav + map processing, on an in-memory graph."""

    def __init__(self):
        self.graph = map_pb2.Graph()
        self.pos = {}                  # id -> (x, y, yaw)
        self.recording = False
        self.last_wp = None
        self.n = 0
        self.trips = []                # (from, to) of the moves
        self.headings = []             # arrival angles requested (relative to the waypoint)
        self.stuck_wp0_m = None        # return to wp_0 stuck (STUCK) at this distance
        self.wp0_offset_m = None       # return to wp_0 "arrived" but off by this much
        self.wp0_returns = 0           # returns to wp_0 done
        self.relocated = False         # relocalized on the tag AFTER a return to wp_0
        self.status = graph_nav_pb2.NavigationFeedbackResponse.STATUS_REACHED_GOAL

    # --- recording -----------------------------------------------------------------------
    def _new_waypoint(self, name):
        self.n += 1
        wid = f"wp-fake-{self.n}"
        w = self.graph.waypoints.add()
        w.id = wid
        w.annotations.name = name
        w.annotations.creation_time.seconds = int(time.time())
        x, y, yaw = ROBOT.x, ROBOT.y, ROBOT.yaw
        self.pos[wid] = (x, y, yaw)
        ko = SE3Pose(x, y, 0.0, Quat.from_yaw(yaw)).inverse()
        w.waypoint_tform_ko.CopyFrom(ko.to_proto())
        if self.last_wp is not None:
            self._edge(self.last_wp, wid, map_pb2.Edge.EDGE_SOURCE_ODOMETRY)
        self.last_wp = wid
        return w

    def _edge(self, a, b, source):
        e = self.graph.edges.add()
        e.id.from_waypoint, e.id.to_waypoint = a, b
        (xa, ya, ta), (xb, yb, tb) = self.pos[a], self.pos[b]
        rel = SE3Pose(xa, ya, 0, Quat.from_yaw(ta)).inverse() * SE3Pose(xb, yb, 0, Quat.from_yaw(tb))
        e.from_tform_to.CopyFrom(rel.to_proto())
        e.annotations.edge_source = source

    def start_recording(self, **kw):
        self.recording = True
        self.last_wp = self._nearest()
        r = recording_pb2.StartRecordingResponse()
        r.status = recording_pb2.StartRecordingResponse.STATUS_OK
        return r

    def stop_recording(self, **kw):
        self.recording = False
        r = recording_pb2.StopRecordingResponse()
        r.status = recording_pb2.StopRecordingResponse.STATUS_OK
        return r

    def get_record_status(self, **kw):
        return NS(is_recording=self.recording)

    def create_waypoint(self, waypoint_name=None, **kw):
        w = self._new_waypoint(waypoint_name or f"auto_{self.n}")
        r = recording_pb2.CreateWaypointResponse()
        r.status = recording_pb2.CreateWaypointResponse.STATUS_OK
        r.created_waypoint.CopyFrom(w)
        return r

    def create_edge(self, edge=None, **kw):
        if not self.recording:
            raise NotRecordingError(None, "NotRecordingError (fake)")
        self.graph.edges.add().CopyFrom(edge)

    # --- GraphNav ------------------------------------------------------------------
    def _nearest(self):
        if not self.pos:
            return None
        return min(self.pos, key=lambda k: np.hypot(self.pos[k][0] - ROBOT.x, self.pos[k][1] - ROBOT.y))

    def download_graph(self, **kw):
        g = map_pb2.Graph()
        g.CopyFrom(self.graph)
        return g

    def get_localization_state(self, **kw):
        st = graph_nav_pb2.GetLocalizationStateResponse()
        wid = self._nearest()
        if wid is not None:
            st.localization.waypoint_id = wid
            x, y, yaw = self.pos[wid]
            rel = SE3Pose(x, y, 0, Quat.from_yaw(yaw)).inverse() * \
                SE3Pose(ROBOT.x, ROBOT.y, 0, Quat.from_yaw(ROBOT.yaw))
            st.localization.waypoint_tform_body.CopyFrom(rel.to_proto())
        return st

    def set_localization(self, **kw):
        if (FIDUCIAL_TAG is not None and kw.get('use_fiducial_id') == FIDUCIAL_TAG[0]
                and kw.get('fiducial_init') == graph_nav_pb2.SetLocalizationRequest.FIDUCIAL_INIT_SPECIFIC):
            if self.wp0_returns > 0:
                self.relocated = True             # from here GraphNav really knows where wp_0 is
            return graph_nav_pb2.SetLocalizationResponse(status=graph_nav_pb2.SetLocalizationResponse.STATUS_OK)
        raise GraphNavServiceResponseError(None, "STATUS_NO_MATCHING_FIDUCIAL (fake: no fiducial in the world)")

    def navigate_to(self, waypoint_id, cmd_duration, command_id=None, travel_params=None,
                    destination_waypoint_tform_body_goal=None, **kw):
        x, y, yaw = self.pos[waypoint_id]
        if destination_waypoint_tform_body_goal is not None:     # turned arrival (angle only)
            yaw += destination_waypoint_tform_body_goal.angle
            self.headings.append(destination_waypoint_tform_body_goal.angle)
        self.trips.append((self._nearest(), waypoint_id))
        self.status = graph_nav_pb2.NavigationFeedbackResponse.STATUS_REACHED_GOAL
        name = next(w.annotations.name for w in self.graph.waypoints if w.id == waypoint_id)
        if name == 'wp_0' and self.stuck_wp0_m is not None:
            x += self.stuck_wp0_m                 # stopped short, on the way from +x
            self.status = graph_nav_pb2.NavigationFeedbackResponse.STATUS_STUCK
        if name == 'wp_0':
            self.wp0_returns += 1
            if self.wp0_offset_m is not None and not self.relocated:
                y += self.wp0_offset_m            # wrong localization: "arrived" to one side
        ROBOT.x, ROBOT.y, ROBOT.yaw = x, y, yaw
        ROBOT.track.append((x, y))
        return 1

    def navigation_feedback(self, command_id, **kw):
        return NS(status=self.status)

    def clear_graph(self, **kw):
        stuck, offset = self.stuck_wp0_m, self.wp0_offset_m
        self.__init__()
        self.stuck_wp0_m, self.wp0_offset_m = stuck, offset

    def upload_graph(self, graph=None, **kw):
        for e in graph.edges:
            self.graph.edges.add().CopyFrom(e)

    def download_waypoint_snapshot(self, snapshot_id, **kw):
        return map_pb2.WaypointSnapshot(id=snapshot_id)

    def download_edge_snapshot(self, snapshot_id, **kw):
        return map_pb2.EdgeSnapshot(id=snapshot_id)

    # --- map processing ------------------------------------------------------------------
    def process_topology(self, params=None, modify_map_on_server=False, **kw):
        return map_processing_pb2.ProcessTopologyResponse(
            status=map_processing_pb2.ProcessTopologyResponse.STATUS_OK)

    def process_anchoring(self, *a, **kw):
        r = map_processing_pb2.ProcessAnchoringResponse(
            status=map_processing_pb2.ProcessAnchoringResponse.STATUS_OK)
        r.iteration = 1
        return r


class FakeWorldObjects:
    """The world-object service: the tag FIDUCIAL_TAG, always in view, or none."""

    def list_world_objects(self, object_type=None, **kw):
        resp = world_object_pb2.ListWorldObjectResponse()
        if FIDUCIAL_TAG is None:
            return resp
        tid, x, y = FIDUCIAL_TAG
        o = resp.world_objects.add()
        o.apriltag_properties.tag_id = tid
        o.apriltag_properties.frame_name_fiducial = f"fiducial_{tid}"
        o.apriltag_properties.frame_name_camera = "back"
        edges = o.transforms_snapshot.child_to_parent_edge_map
        edges['vision'].parent_frame_name = ''
        edges['vision'].parent_tform_child.rotation.w = 1.0
        e = edges[f"fiducial_{tid}"]
        e.parent_frame_name = 'vision'
        e.parent_tform_child.position.x, e.parent_tform_child.position.y = x, y
        e.parent_tform_child.rotation.w = 1.0
        return resp


def _robot_state_with_odom():
    """Robot state with only odom -> body at the fake robot's pose (for
    initialize_with_fiducial: the rest of the mission gets a state that fails)."""
    from bosdyn.api import robot_state_pb2
    st = robot_state_pb2.RobotState()
    edges = st.kinematic_state.transforms_snapshot.child_to_parent_edge_map
    edges['odom'].parent_frame_name = ''
    edges['odom'].parent_tform_child.rotation.w = 1.0
    body = SE3Pose(ROBOT.x, ROBOT.y, 0, Quat.from_yaw(ROBOT.yaw))
    edges['body'].parent_frame_name = 'odom'
    edges['body'].parent_tform_child.CopyFrom(body.to_proto())
    return st


_real_initialize_with_fiducial = map_recording.RecordingInterface.initialize_with_fiducial


def _initialize_with_fiducial(self, robot_state_client, fiducial_id=None):
    return _real_initialize_with_fiducial(self, NS(get_robot_state=_robot_state_with_odom), fiducial_id)


map_recording.RecordingInterface.initialize_with_fiducial = _initialize_with_fiducial


class FakeRobot:
    def __init__(self, gn):
        self.gn = gn
        self.logger = logging.getLogger("fake-robot")
        self.time_sync = NS(wait_for_sync=lambda *a, **k: None)
        self._current_user = "prova"
        self.powered = False
        self.state = NS(get_robot_state=lambda: (_ for _ in ()).throw(RpcError(None, "fake state")))
        self.commands = NS(robot_command=lambda *a, **k: 1)

    def ensure_client(self, name):
        if name in ('recording-service', 'graph-nav-service', 'map-processing-service'):
            return self.gn
        if name == 'robot-state':
            return self.state
        if name == 'world-objects':
            return FakeWorldObjects()
        return self.commands

    def power_on(self, **kw):
        self.powered = True

    def power_off(self, **kw):
        self.powered = False

    def is_powered_on(self):
        return self.powered


def run_mission(walls=None, name='MISSION', fiducial=None, stuck_wp0_m=None, wp0_offset_m=None,
                extra_args=()):
    """A whole fake mission (the real run.main()) in the world walls (default WORLDS['A']),
    the robot at START, the area LENGTH x WIDTH. Returns ok (main's result), log, gn (the fake
    GraphNav), root (the data folder), seconds, out (what went to the screen).
    E2E_LOG_DIR=folder also saves the log there (tools/compare_logs.py)."""
    global FIDUCIAL_TAG, WORLD, ROBOT
    FIDUCIAL_TAG = fiducial
    WORLD, ROBOT = World(WORLDS['A'] if walls is None else walls, ghosts=True), Robot(*START)
    safe_frontier.OBSTACLE_HISTORY.reset()
    low_obstacles.HISTORY.reset()
    gn = FakeGraphNav()
    gn.stuck_wp0_m = stuck_wp0_m
    gn.wp0_offset_m = wp0_offset_m
    robot = FakeRobot(gn)
    robot.state = robot.commands = RTSpot()          # the cruise as in the field
    connection.setLogInfo = lambda o: (robot, NS(), robot.state, None)
    connection.SimpleEstop = lambda r, n: NS(stop=lambda: None, allow=lambda: None, release=lambda: None)
    bosdyn.client.lease.LeaseKeepAlive = lambda *a, **k: contextlib.nullcontext()
    mission_run.blocking_stand = lambda *a, **k: None
    spot_grid.LocalGrid = lambda r: FakeLocalGrid()
    safe_frontier.ArcVerificationTracker = PlanTracker

    root = tempfile.mkdtemp(prefix="fake_mission_", dir=RUN_DIR)
    mission_run.DATA_ROOT = root                                    # data folders here
    argv = sys.argv
    sys.argv = ["run_mission.py", "--length", str(LENGTH), "--width", str(WIDTH),
                "--density", "4", "--seed", "1"] + list(extra_args)
    t0 = time.time()
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out):
            ok = mission_run.main()
    finally:
        sys.argv = argv
    logs = [os.path.join(dp, f) for dp, _, fs in os.walk(os.path.join(root, "MissionLogs")) for f in fs
            if f == "mission_log.txt"]
    log = open(logs[0]).read() if logs else out.getvalue()
    if os.environ.get('E2E_LOG_DIR'):
        os.makedirs(os.environ['E2E_LOG_DIR'], exist_ok=True)
        with open(os.path.join(os.environ['E2E_LOG_DIR'], name + ".log"), "w") as fh:
            fh.write(log)
    return dict(ok=ok, log=log, gn=gn, root=root, seconds=time.time() - t0, out=out.getvalue())
