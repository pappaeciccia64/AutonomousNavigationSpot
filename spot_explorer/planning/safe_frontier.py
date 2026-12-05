"""Safe frontier: how far the planned path is confirmed free now, on the filtered scan; the
planning thread of the cruise (ArcVerificationTracker)."""
import threading
import time
import traceback

import numpy as np

from spot_explorer.perception import geometry, slopes, spot_grid
from spot_explorer.robot.errors import ROBOT_ERRORS, describe
from spot_explorer import missionLog as ML
from spot_explorer import planar


# =========================================================================
# Temporal filter on obstacle_distance
#
# obstacle_distance fluctuates by a few centimetres between two scans even with the robot
# still (1.5 cm on average, 7.3 cm peak), i.e. as much as the air margin it is compared
# with: without a filter a path grazing an obstacle flips from "free" to "blocked"
# and back at every scan. Two remedies:
#   - MEDIAN over the last OBSTACLE_MEDIAN_FRAMES readings of the same world cell: an
#     isolated spike does not decide alone. Costs at most one scan of delay.
#   - HYSTERESIS: a cell becomes blocking below FRONTIER_CLEARANCE_M and becomes free again
#     only above FRONTIER_CLEARANCE_M + OBSTACLE_HYSTERESIS_M.
#
# The origins of Spot's grids are integer multiples of the cell, so realigning two
# scans is an index shift, without interpolation. If the shift is not
# integer or the cell size changes, the history is reset.
# =========================================================================
OBSTACLE_MEDIAN_FRAMES = 3
OBSTACLE_HYSTERESIS_M = 0.04


class _ObstacleHistory:
    """
    History of obstacle_distance aligned to the world, shared between the main loop and
    the frontier thread (the scans come from the same robot fractions of a second apart:
    more samples make the median better, not worse).

    update() returns (median, latch): the median to use instead of the raw reading, and
    the boolean mask of the cells the hysteresis considers blocking.
    """

    def __init__(self, frames=OBSTACLE_MEDIAN_FRAMES, hysteresis_m=OBSTACLE_HYSTERESIS_M):
        self._lock = threading.Lock()
        self._frames = max(1, int(frames))
        self._hyst = float(hysteresis_m)
        self._hist = []          # [(od 2D, ix, iy)] -- ix/iy = origin in world CELLS
        self._latch = None       # 2D bool, aligned to the last element of _hist
        self._latch_ij = None
        self._cell_size = None

    def reset(self):
        with self._lock:
            self._hist = []
            self._latch = None
            self._latch_ij = None
            self._cell_size = None

    @staticmethod
    def _align(src, dix, diy, shape):
        """
        src re-read in the indices of a grid shifted by (dix, diy) cells: the value the
        new grid sees at (r, c) is at src[r + diy, c + dix]. Outside src: NaN for floats,
        False for booleans.
        """
        rows, cols = shape
        fill = False if src.dtype == bool else np.nan
        out = np.full(shape, fill, dtype=src.dtype if src.dtype == bool else np.float64)
        r0, c0 = max(0, diy), max(0, dix)                       # first valid index in src
        rr0, cc0 = max(0, -diy), max(0, -dix)                   # where it ends up in out
        nr = min(src.shape[0] - r0, rows - rr0)
        nc = min(src.shape[1] - c0, cols - cc0)
        if nr > 0 and nc > 0:
            out[rr0:rr0 + nr, cc0:cc0 + nc] = src[r0:r0 + nr, c0:c0 + nc]
        return out

    # Tolerance on the remainder of the shift, as a fraction of a cell. The shift is measured
    # between two CONSECUTIVE grids, never from an absolute origin: cell_size arrives as float32
    # (0.029999999329447746), and on a distant origin the error would exceed the tolerance.
    _SHIFT_TOL_CELLS = 0.05

    def update(self, od, origin_x, origin_y, cell_size):
        od = np.asarray(od, dtype=np.float64)
        cs = float(cell_size)
        ox, oy = float(origin_x), float(origin_y)

        def shift_from(old_ox, old_oy):
            """(dix, diy) in cells, or None if the shift is not integer."""
            fx, fy = (ox - old_ox) / cs, (oy - old_oy) / cs
            dix, diy = int(round(fx)), int(round(fy))
            if abs(fx - dix) > self._SHIFT_TOL_CELLS or abs(fy - diy) > self._SHIFT_TOL_CELLS:
                return None
            return dix, diy

        with self._lock:
            if self._cell_size is not None and abs(self._cell_size - cs) > 1e-9:
                self._hist = []
                self._latch = None
                self._latch_ij = None
            self._cell_size = cs

            stack = [od]
            for (old, old_ox, old_oy) in self._hist:
                if old.shape != od.shape:
                    continue
                sh = shift_from(old_ox, old_oy)
                if sh is None:
                    continue
                stack.append(self._align(old, sh[0], sh[1], od.shape))
            if len(stack) > 1:
                with np.errstate(invalid='ignore'):
                    med = np.nanmedian(np.stack(stack, axis=0), axis=0)
                med = np.where(np.isfinite(med), med, od)
            else:
                med = od.copy()

            thr = geometry.FRONTIER_CLEARANCE_M
            latch = med < thr
            if self._latch is not None and self._latch_ij is not None:
                sh = shift_from(self._latch_ij[0], self._latch_ij[1])
                if sh is not None:
                    prev = self._align(self._latch, sh[0], sh[1], od.shape)
                    latch |= prev & (med < thr + self._hyst)

            self._hist.append((od, ox, oy))
            if len(self._hist) > self._frames:
                self._hist.pop(0)
            self._latch = latch
            self._latch_ij = (ox, oy)

        return med, latch


OBSTACLE_HISTORY = _ObstacleHistory()


class GridSnapshot:
    """
    A scan ready for the frontier. All arrays are 2D (num_y, num_x), with the same ordering
    used everywhere in the project: row = y, column = x, origin at the bottom-left corner
    (see slopes._gather_heights).

    blocked_latch: hysteresis mask (see _ObstacleHistory); None = no filter.
    """
    __slots__ = ('obstacle_dist', 'rough_veto', 'seen', 'terrain', 'origin_x', 'origin_y',
                 'cell_size', 'robot_x', 'robot_y', 'time', 'valid', 'blocked_latch', 'robot_yaw',
                 'plane_field')

    def __init__(self, obstacle_dist, rough_veto, seen, terrain, origin_x, origin_y, cell_size,
                 robot_x, robot_y, timestamp=None, valid=None, blocked_latch=None, robot_yaw=None):
        self.blocked_latch = blocked_latch
        # Robot yaw in the same snapshot, to recognize the cells under the
        # body (see _under_body). None = unknown: the inscribed circle is used.
        self.robot_yaw = None if robot_yaw is None else float(robot_yaw)
        self.obstacle_dist = obstacle_dist
        self.rough_veto = rough_veto
        self.seen = seen
        self.terrain = terrain
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.cell_size = float(cell_size)
        self.robot_x = float(robot_x)
        self.robot_y = float(robot_y)
        self.time = time.time() if timestamp is None else timestamp
        self.valid = valid      # is_valid 2D (None = all reliable): for the slope profile
        self.plane_field = None  # computed at the first use (_plane_field)

    def at(self, x, y, yaw):
        """The same scan with the robot at (x, y, yaw): the cells under the body and around it
        (the exemptions of sample_flags) are those of where the robot is now."""
        other = GridSnapshot.__new__(GridSnapshot)
        for k in self.__slots__:
            setattr(other, k, getattr(self, k))
        other.robot_x, other.robot_y = float(x), float(y)
        other.robot_yaw = None if yaw is None else float(yaw)
        return other


def make_grid_snapshot(cells_obstacle_dist, rough_values, is_valid, terrain_valid_raw,
                       terrain_corrected, num_x, num_y, origin_x, origin_y, cell_size,
                       robot_x, robot_y, unwritten=None, robot_yaw=None):
    """
    Build the snapshot from the flat vectors the code already computes at every scan.

    - rough_veto: same criterion as fuse_obstacle_mask (roughness > threshold, on a valid cell).
    - seen: the sensor gave a height for that cell (raw terrain_valid, compared with
      spot_grid.TERRAIN_VALID_MIN and not with 0: after scale and offset 0 becomes +/-5e-17).
      It is not is_valid: is_valid also excludes the cells discarded by the ground height
      filter (walls), which have been seen; obstacle_distance flags the obstacle.
    - unwritten: cells never written by the sensors (correct_terrain with return_unwritten=True):
      they count as not seen, so the frontier stops there with 'end_of_data'.
    """
    shape = (num_y, num_x)
    rough = np.asarray(rough_values, dtype=np.float64).reshape(shape)
    valid = np.asarray(is_valid, dtype=bool).reshape(shape)
    if terrain_valid_raw is not None and np.size(terrain_valid_raw) == num_x * num_y:
        seen = np.asarray(terrain_valid_raw).reshape(shape) >= spot_grid.TERRAIN_VALID_MIN
    else:
        seen = np.ones(shape, dtype=bool)
    if unwritten is not None and np.size(unwritten) == num_x * num_y:
        seen = seen & ~np.asarray(unwritten, dtype=bool).reshape(shape)
    # Temporal filter + hysteresis on obstacle_distance (see _ObstacleHistory): frontier and
    # rotation check read this snapshot, not the raw reading.
    od_raw = np.asarray(cells_obstacle_dist, dtype=np.float64).reshape(shape)
    od_filtered, latch = OBSTACLE_HISTORY.update(od_raw, origin_x, origin_y, cell_size)

    return GridSnapshot(
        obstacle_dist=od_filtered,
        rough_veto=(rough > spot_grid.ROUGH_THRESHOLD) & valid,
        seen=seen,
        terrain=np.asarray(terrain_corrected, dtype=np.float64).reshape(shape),
        origin_x=origin_x, origin_y=origin_y, cell_size=cell_size,
        robot_x=robot_x, robot_y=robot_y, valid=valid, blocked_latch=latch, robot_yaw=robot_yaw)


def _plane_field(snap):
    """Plane gradient field of the snapshot, on the cells usable as
    terrain (spot_grid.slope_usable_mask, as the PRM), once per snapshot."""
    if snap.plane_field is None:
        t = np.asarray(snap.terrain, dtype=np.float64)
        v = np.ones(t.shape, dtype=bool) if snap.valid is None else np.asarray(snap.valid, dtype=bool)
        v = spot_grid.slope_usable_mask(v, snap.obstacle_dist, t.shape)
        gx, gy, _ = slopes.plane_gradient_field(np.where(v, t, np.nan), v, snap.cell_size,
                                                half_window_m=slopes.PLANE_EDGE_HALF_WINDOW_M)
        snap.plane_field = (gx, gy)
    return snap.plane_field


def _under_body(snap, xs, ys):
    """
    True for the points that lie under the ROBOT'S BODY now: rectangle
    +/-ROBOT_HALF_LENGTH_M x +/-ROBOT_HALF_WIDTH_M around the pose, oriented with the
    snapshot's yaw. Without yaw, the inscribed circle (radius half width), which lies under
    the body in any orientation.

    The robot is there, so there is no obstacle to enter: those points never stop the
    frontier (same principle as geometry.rotation_is_clear).
    """
    dx = np.asarray(xs, dtype=np.float64) - snap.robot_x
    dy = np.asarray(ys, dtype=np.float64) - snap.robot_y
    yaw = getattr(snap, 'robot_yaw', None)
    if yaw is None:
        return np.hypot(dx, dy) <= geometry.ROBOT_HALF_WIDTH_M
    along, across = planar.rotate(dx, dy, yaw)
    return (np.abs(along) <= geometry.ROBOT_HALF_LENGTH_M) & (np.abs(across) <= geometry.ROBOT_HALF_WIDTH_M)


def _cells(snap, xs, ys):
    """Cell indices for direct indexing (no neighbour search) + 'inside' mask."""
    ny, nx = snap.obstacle_dist.shape
    cols = np.floor((xs - snap.origin_x) / snap.cell_size).astype(np.int64)
    rows = np.floor((ys - snap.origin_y) / snap.cell_size).astype(np.int64)
    inside = (rows >= 0) & (rows < ny) & (cols >= 0) & (cols < nx)
    return np.clip(rows, 0, ny - 1), np.clip(cols, 0, nx - 1), inside


def sample_flags(snap, xs, ys, thr):
    """
    The rule of "can the robot pass here now", point by point, on the scan of this cycle: the
    safe frontier applies it along the path, the PRM to the edges of the scan window
    (edge_evaluation, frontier rule for the edges), so the graph and the frontier cannot disagree on what
    the scan sees. For samples (xs, ys) and the threshold thr (scalar or per sample) on the
    distance from the centre line to the nearest obstacle:
        no_data   outside the window, or never seen (except within FRONTIER_ROBOT_RADIUS_M of
                  the robot: under and around the body the sensors do not see the ground)
        obstacle  obstacle_distance below thr, or a cell held blocking by the hysteresis (see
                  _ObstacleHistory), except under the body
        rough     roughness veto, except within FRONTIER_ROBOT_RADIUS_M of the robot
    Returns (rows, cols, inside, od, under_body, no_data, obstacle, rough).
    """
    rows, cols, inside = _cells(snap, xs, ys)
    od = snap.obstacle_dist[rows, cols]
    near_robot = np.hypot(xs - snap.robot_x, ys - snap.robot_y) <= geometry.FRONTIER_ROBOT_RADIUS_M
    under_body = _under_body(snap, xs, ys)
    no_data = ~inside | (~snap.seen[rows, cols] & ~near_robot)
    obstacle = inside & (od < thr) & ~under_body
    if snap.blocked_latch is not None:
        obstacle |= inside & snap.blocked_latch[rows, cols] & ~under_body
    rough = inside & snap.rough_veto[rows, cols] & ~near_robot
    return rows, cols, inside, od, under_body, no_data, obstacle, rough


def _polyline_samples(polyline, step):
    """Equally spaced samples along the polyline: (xs, ys, s, segment index)."""
    xs, ys, ss, seg = [], [], [], []
    s0 = 0.0
    for k in range(len(polyline) - 1):
        (x1, y1), (x2, y2) = polyline[k], polyline[k + 1]
        L = float(np.hypot(x2 - x1, y2 - y1))
        if L < 1e-9:
            continue
        n = max(1, int(np.ceil(L / step)))
        t = np.arange(n) / n                      # the last point is the first of the next segment
        xs.append(x1 + t * (x2 - x1)); ys.append(y1 + t * (y2 - y1))
        ss.append(s0 + t * L); seg.append(np.full(n, k))
        s0 += L
    if not xs:
        x, y = polyline[0]
        return np.array([x]), np.array([y]), np.array([0.0]), np.array([0]), 0.0
    x_last, y_last = polyline[-1]
    xs.append([x_last]); ys.append([y_last]); ss.append([s0]); seg.append([len(polyline) - 2])
    return (np.concatenate(xs), np.concatenate(ys), np.concatenate(ss),
            np.concatenate(seg).astype(int), s0)


def compute_safe_frontier(polyline, snap):
    """
    How far the path is confirmed free now, for the robot walking it facing where it goes:
    the centre line at least FRONTIER_CLEARANCE_M (half width + ROBOT_CLEARANCE_AIR_M) from
    every obstacle, with the hysteresis of the filtered scan (sample_flags), no roughness veto,
    seen ground, and no stretch too steep. The last segment is extended by half a body length
    beyond the goal, to check the ground under the nose when the robot gets there. The samples
    under the robot's body now are never an obstacle (see _under_body).

    polyline: [(x, y), ...] -- the first point is the robot position, then the waypoints.
    snap: GridSnapshot of the scan.

    Returns: dict with
        dist        distance along the path of the first non-free point (m)
        reason      see the module docstring
        stop_xy     where the frontier stops
        value       the value that stopped the frontier (obstacle_distance, slope, ...)
        path_len    length of the real path, without extension
        od_robot    obstacle_distance under the robot
        clearance, clearance_nominal   the minimum distance applied (the same)
        half_along  the half body length the nose takes beyond the centre
        robot_xy, time
    """
    half_along = geometry.FRONTIER_BODY_HALF_LENGTH_M
    clearance = geometry.ROBOT_HALF_WIDTH_M + geometry.ROBOT_CLEARANCE_AIR_M
    pl = [(float(x), float(y)) for x, y in polyline]

    # Real length and extension beyond the goal
    path_len = float(sum(np.hypot(pl[k + 1][0] - pl[k][0], pl[k + 1][1] - pl[k][1])
                         for k in range(len(pl) - 1)))
    if len(pl) >= 2:
        (xa, ya), (xb, yb) = pl[-2], pl[-1]
        L = np.hypot(xb - xa, yb - ya)
        if L > 1e-6:
            pl.append((xb + half_along * (xb - xa) / L, yb + half_along * (yb - ya) / L))

    xs, ys, ss, seg, _ = _polyline_samples(pl, geometry.FRONTIER_SAMPLE_STEP_M)

    r0, c0, in0 = _cells(snap, np.array([snap.robot_x]), np.array([snap.robot_y]))
    od_robot = float(snap.obstacle_dist[r0[0], c0[0]]) if in0[0] else np.inf

    # The rule point by point (sample_flags). Hysteresis: a cell already blocking stays so
    # until it rises above FRONTIER_CLEARANCE_M + OBSTACLE_HYSTERESIS_M (see _ObstacleHistory).
    rows, cols, inside, od, under_body, no_data, obstacle, rough = sample_flags(snap, xs, ys, clearance)

    bad = no_data | obstacle | rough
    result = dict(path_len=path_len, od_robot=od_robot, clearance=clearance,
                  clearance_nominal=clearance, half_along=half_along,
                  robot_xy=(snap.robot_x, snap.robot_y), time=snap.time)

    if bad.any():
        k = int(np.argmax(bad))
        if no_data[k]:
            reason, value = 'end_of_data', None
        elif obstacle[k]:
            reason, value = 'obstacle', float(od[k])
            # The threshold at that point and whether the hysteresis decided, for the log:
            # without it, an obstacle at 0.31 m stopping the robot would look like a contradiction.
            result['stop_threshold'] = clearance
            result['stop_by_latch'] = bool(snap.blocked_latch is not None
                                           and snap.blocked_latch[rows[k], cols[k]] and od[k] >= clearance)
        else:
            reason, value = 'roughness', None
        dist, stop_xy = float(ss[k]), (float(xs[k]), float(ys[k]))
    else:
        reason, value = 'end_of_path', None
        dist, stop_xy = float(ss[-1]), (float(xs[-1]), float(ys[-1]))

    # Slope on the stretches already confirmed free, segment by segment: if a stretch is
    # too steep the frontier moves back to its start. Same function and same threshold as the
    # PRM on the edge between the nodes (the PRM also uses the value with the body, so it is
    # stricter: the frontier cannot refuse for slope an edge the PRM has accepted).
    if slopes.FRONTIER_SLOPE_MIN_LENGTH_M > 0:
        s_start = 0.0
        for k in range(len(pl) - 1):
            (x1, y1), (x2, y2) = pl[k], pl[k + 1]
            L = float(np.hypot(x2 - x1, y2 - y1))
            if s_start >= dist:
                break
            free_len = min(L, dist - s_start)
            if free_len >= slopes.FRONTIER_SLOPE_MIN_LENGTH_M:
                f = free_len / L
                # The same estimate as the PRM (the plane), so the frontier does not refuse edges
                # the PRM accepted.
                gx, gy = _plane_field(snap)
                long_s, lat_s, has = slopes.plane_slope_along(
                    gx, gy, snap.origin_x, snap.origin_y, snap.cell_size,
                    x1, y1, x1 + f * (x2 - x1), y1 + f * (y2 - y1))
                if has and max(long_s, lat_s) > slopes.SLOPE_THRESHOLD:
                    reason, value = 'slope', float(max(long_s, lat_s))
                    dist, stop_xy = s_start, (x1, y1)
                    break
            s_start += L

    result.update(dist=dist, reason=reason, stop_xy=stop_xy, value=value)
    return result


def allowed_advance(frontier):
    """
    How far the robot CENTRE can advance along the path.

    If the whole path (extension included) is free, up to the goal. Otherwise the centre
    stops half a body length + margin before the first non-free point, so the nose also
    stays on confirmed terrain. This also holds for 'end_of_data': the nose must not end up
    on terrain never seen.
    """
    if frontier['reason'] == 'end_of_path':
        return frontier['path_len']
    return max(0.0, frontier['dist'] - frontier['half_along'] - geometry.FRONTIER_MARGIN_M)


def point_along(polyline, s):
    """The point at distance s along the polyline (clamped at the ends) and the segment index."""
    s_acc = 0.0
    for k in range(len(polyline) - 1):
        (x1, y1), (x2, y2) = polyline[k], polyline[k + 1]
        L = float(np.hypot(x2 - x1, y2 - y1))
        if s <= s_acc + L or k == len(polyline) - 2:
            t = 0.0 if L < 1e-9 else min(1.0, max(0.0, (s - s_acc) / L))
            return (x1 + t * (x2 - x1), y1 + t * (y2 - y1)), k
        s_acc += L
    return polyline[-1], max(0, len(polyline) - 2)


# =============================================================================
# Background checker: keeps the frontier up to date while the robot walks.
# =============================================================================
class ArcVerificationTracker:
    """
    The planning thread of the cruise: start_planning(job) makes it run job() -- the whole
    planning cycle, see mission/planning_cycle.CruisePlanner -- every period_s and publish its
    result as the plan (get_plan, with 'version' and 'time'). While it plans, the thread is the
    only one touching graph and maps; stop_planning() returns when the cycle running has
    ended, so after it the main thread can take them back.

    Errors in the thread (robot/errors.py): a robot error (an SDK request failing) is logged
    and the next cycle tries again; anything else is a bug: it is kept in `error`, printed
    once with its traceback, and the thread stops planning and checking. The main thread
    calls raise_if_failed() and the bug goes up there, to the emergency procedure of
    mission/run.py (user, 25-11: bugs in the decisions are not hidden).
    """

    def __init__(self, robot):
        self.robot = robot
        self._lock = threading.Lock()
        self._running = False
        self._thread = None
        self._job = None              # the planning cycle to run (None = idle)
        self._job_period_s = 0.4
        self._plan = None
        self._plan_version = 0
        self._plan_cond = threading.Condition(self._lock)   # notified at every plan published
        self._cycle_lock = threading.Lock()   # held for the whole planning cycle
        self.error = None             # (exception, traceback text): a bug in the thread

    # --- interface for the main loop -----------------------------------------------------
    def start_planning(self, job, period_s=0.4):
        """Planning mode: run job() every period_s at most and publish its result (get_plan);
        a cycle longer than period_s is followed at once by the next. job() returning None
        publishes nothing."""
        with self._lock:
            self._job, self._job_period_s = job, float(period_s)
            self._plan = None

    def stop_planning(self):
        """Planning stopped. Returns when the planning cycle running has ended."""
        with self._lock:
            self._job = None
        with self._cycle_lock:
            pass

    def raise_if_failed(self):
        """Re-raise in the caller's thread the bug that stopped this thread, if any (see the
        class docstring), with the thread's traceback in the message."""
        err = self.error
        if err is not None:
            exc, tb = err
            try:
                again = type(exc)(f"{exc} [raised in the planning thread]\n{tb}")
            except Exception:                   # an exception type with its own constructor
                again = RuntimeError(f"{describe(exc)} [raised in the planning thread]\n{tb}")
            raise again from exc

    def _fail(self, where, e):
        """A bug in the thread: kept, printed once, and the thread stops planning."""
        tb = traceback.format_exc()
        with self._lock:
            if self.error is None:
                self.error = (e, tb)
            self._job = None
            self._running = False
            self._plan_cond.notify_all()
        ML.safe_frontier_thread_bug(where, e, tb)

    def get_plan(self):
        """Last plan published (dict, with 'version' and 'time'), or None."""
        with self._lock:
            return self._plan

    def wait_plan(self, after_version, timeout):
        """Wait until a plan newer than after_version is published, at most timeout s. Returns
        that plan, or None at the timeout."""
        with self._plan_cond:
            self._plan_cond.wait_for(lambda: self._plan is not None and self._plan['version'] > after_version,
                                     timeout=timeout)
            p = self._plan
            return p if p is not None and p['version'] > after_version else None

    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._process_loop, daemon=True)
        self._thread.start()
        ML.safe_frontier_arcverificationtracker_safe_frontier_started()

    def stop(self):
        self._running = False
        ML.safe_frontier_arcverificationtracker_stopped()

    # --- background loop -------------------------------------------------------------------
    def _process_loop(self):
        while self._running:
            with self._lock:
                job, period = self._job, self._job_period_s
            if job is not None:
                self._planning_cycle(job, period)
            else:
                time.sleep(0.2)

    def _planning_cycle(self, job, period):
        t0 = time.time()
        with self._cycle_lock:
            with self._lock:
                if self._job is not job:      # stop_planning in the meantime
                    return
            try:
                plan = job()
            except ROBOT_ERRORS as e:
                ML.safe_frontier_robot_error_planning(e)
                plan = dict(status='error', error=repr(e))
            except Exception as e:              # a bug: kept for the main thread (raise_if_failed)
                self._fail("planning cycle", e)
                return
            if plan is not None:              # None: the cycle had nothing new (same Spot grid)
                with self._lock:
                    self._plan_version += 1
                    plan['version'], plan['time'] = self._plan_version, time.time()
                    self._plan = plan
                    self._plan_cond.notify_all()
        time.sleep(max(0.0, period - (time.time() - t0)))
