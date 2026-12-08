"""
Event-driven planning: a cycle starts as soon as the previous one ends (at most every
MIN_PERIOD_S: planning_cycle.PLAN_PERIOD_S) and a Spot grid already processed is not processed
again: the cycle publishes nothing, unless the last grid processed is older than MAX_SKIP_S,
so plans keep coming if Spot stops renewing its grids. tools/grid_rate_check.py measures how
often Spot renews them. The stop for no new
plan (attempt_cruise.plan_stale_s) stays at PLAN_STALE_PERIODS x the period of the main code:
until 05-12 it followed the variant's period, 3 x 0.03 s, shorter than one cycle (~0.13 s), and
the cruise stopped almost at every cycle (test_cruise scenario 5: 21 cruises instead of 1).

Until 05-12 the main code had plan_period() and CruisePlanner._skip_grid() for this; the cleanup
took them out (the main code never skipped). Now: PLAN_PERIOD_S set directly; the decision
taken where the cycle reads the grid time (CruisePlanner._grid_time, right after the scan
download), which ends the cycle with _Skip before the maps; CruisePlanner.__call__ turns it
into "nothing published" (None) and counts it; timing_summary adds "(N not processed)".
"""
import time

from spot_explorer.mission import attempt_cruise, planning_cycle
from hook import chain, replace

DESCRIPTION = "planning cycle as soon as possible, skipping grids already processed"
MIN_PERIOD_S = 0.03
MAX_SKIP_S = 0.6


class _Skip(BaseException):
    """Ends a cycle on a grid already processed (BaseException: no handler of the cycle takes it)."""


def apply():
    cls = planning_cycle.CruisePlanner
    base_period = planning_cycle.PLAN_PERIOD_S
    grid_time, call, summary = cls._grid_time, cls.__call__, cls.timing_summary

    def _grid_time(self, scan):
        dt = grid_time(self, scan)
        now = time.time()
        last = getattr(self, '_processed_t', None)
        if dt is not None and dt <= 1e-6 and last is not None and now - last < MAX_SKIP_S:
            raise _Skip()
        self._processed_t = now
        return dt

    def __call__(self):
        try:
            return call(self)
        except _Skip:
            self.skipped = getattr(self, 'skipped', 0) + 1
            return None

    def timing_summary(self):
        txt = summary(self)
        n = getattr(self, 'skipped', 0)
        return txt + (f" ({n} not processed)" if txt and n else "")

    return chain(replace(attempt_cruise, 'plan_stale_s', lambda: attempt_cruise.PLAN_STALE_PERIODS * base_period),
                 replace(planning_cycle, 'PLAN_PERIOD_S', MIN_PERIOD_S),
                 replace(cls, '_grid_time', _grid_time),
                 replace(cls, '__call__', __call__),
                 replace(cls, 'timing_summary', timing_summary))
