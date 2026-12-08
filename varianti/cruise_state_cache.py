"""
One thread reads the robot state for everybody (state_cache.py here), and the readers of the
attempt (command feedback, paths sent, tilt recorder, fall check, ground height of the planning
thread, the pose at the attempt start, the GraphNav breadcrumbs) take its last reading, at most
state_cache.MAX_AGE_S old, instead of a network request each.

Hooked on GoalAttempt.__init__: its robot_state_client becomes the shared cache. Until 05-12
the main code had CruiseSteps._cruise_state_client() for this, the cruise only; the cleanup
took it out (it only returned robot_state_client), so the cache now covers the whole attempt.
Outside the attempts (GraphNav trips, the return to wp_0) nothing changes. At the end of the
program the cache prints its summary line ([VARIANTS] state cache: ...).
"""
import atexit

from spot_explorer.mission import goal_attempt
from hook import replace
import state_cache

DESCRIPTION = "the attempt reads the robot state from one shared reader instead of a request per reader"


def _summary():
    for cache in state_cache._SHARED.values():
        print(f"[VARIANTS] state cache: {cache.summary()}")


def apply():
    init = goal_attempt.GoalAttempt.__init__

    def __init__(self, *a, **k):
        init(self, *a, **k)
        self.robot_state_client = state_cache.shared(self.robot_state_client)

    atexit.register(_summary)
    restore = replace(goal_attempt.GoalAttempt, '__init__', __init__)

    def off():
        restore()
        atexit.unregister(_summary)
    return off
