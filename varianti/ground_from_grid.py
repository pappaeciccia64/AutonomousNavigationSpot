"""
Ground height of the obstacle layer from the ground plane frame ('gpe') carried by the grid
itself, when there, instead of a robot state request (spot_grid.LocalGrid.
compute_ground_height_in_vision_frame, asked once per scan by return_local_grid).

Saves the second network round trip of every scan and takes the ground at the instant of the
grid. Without the frame: the robot state request, as in the main code. COUNTS says which source
was used; the line "[VARIANTS] ground height: ..." at the end of the program.
tools/grid_rate_check.py says whether the grids of the robot carry the frame; the simulated
ones do (spot_explorer/sim/robot.py: the grid snapshot has the body frames, 'gpe' included).

Until 05-12 the main code had LocalGrid._ground_z_of_grid() for this (it returned None); the
cleanup took it out. Now: return_local_grid decodes each layer with unpack_grid(lg) right before
asking the ground height, so the variant keeps the layer being decoded (per thread: the planning
thread and the main thread both fetch scans) and answers the ground height from its snapshot.
"""
import atexit
import threading

from bosdyn.client.frame_helpers import GROUND_PLANE_FRAME_NAME, VISION_FRAME_NAME, get_a_tform_b

from spot_explorer.perception import spot_grid
from hook import chain, replace

DESCRIPTION = "ground height from the grid's own frame (one network request less per scan)"
COUNTS = {'grid': 0, 'robot_state': 0}
_LAYER = threading.local()


def _summary():
    if COUNTS['grid'] + COUNTS['robot_state']:
        print(f"[VARIANTS] ground height: from the grid {COUNTS['grid']}, "
              f"from a robot state request {COUNTS['robot_state']}")


def apply():
    cls = spot_grid.LocalGrid
    unpack, ground = cls.unpack_grid, cls.compute_ground_height_in_vision_frame

    def unpack_grid(self, local_grid_proto):
        _LAYER.proto = local_grid_proto
        return unpack(self, local_grid_proto)

    def compute_ground_height_in_vision_frame(self, robot_state_client, timeout=None):
        lg = getattr(_LAYER, 'proto', None)
        try:
            tf = get_a_tform_b(lg.local_grid.transforms_snapshot, VISION_FRAME_NAME, GROUND_PLANE_FRAME_NAME)
        except Exception:
            tf = None
        if tf is None:
            COUNTS['robot_state'] += 1
            return ground(self, robot_state_client, timeout)
        COUNTS['grid'] += 1
        return float(tf.position.z)

    atexit.register(_summary)
    restore = chain(replace(cls, 'unpack_grid', unpack_grid),
                    replace(cls, 'compute_ground_height_in_vision_frame', compute_ground_height_in_vision_frame))

    def off():
        restore()
        atexit.unregister(_summary)
    return off
