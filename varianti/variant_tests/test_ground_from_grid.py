#!/usr/bin/env python3
"""
The ground_from_grid variant without the robot: a real LocalGrid proto of the Boston Dynamics
SDK (obstacle_distance, 16 x 16 cells) whose snapshot carries, or not, the ground plane frame.

    python3 varianti/variant_tests/test_ground_from_grid.py

Through the real LocalGrid.return_local_grid (its download replaced by the proto). Checks:
variant off, the ground height comes from the robot state request; on, from the grid when it
carries 'gpe' (no request), from the request when it does not; the points of the layer are the
same either way when the two heights agree.
"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))    # varianti/
sys.path[:0] = [HERE, os.path.dirname(HERE)]
import numpy as np                                               # noqa: E402
from bosdyn.api import geometry_pb2, local_grid_pb2, robot_state_pb2  # noqa: E402
from spot_explorer.perception import spot_grid                   # noqa: E402
import ground_from_grid                                          # noqa: E402

FAILS = []
GROUND_Z = -0.48


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def snapshot(with_gpe, gpe_z=GROUND_Z):
    snap = geometry_pb2.FrameTreeSnapshot()
    def edge(child, parent, x=0.0, y=0.0, z=0.0):
        e = snap.child_to_parent_edge_map[child]
        e.parent_frame_name = parent
        e.parent_tform_child.position.x, e.parent_tform_child.position.y, e.parent_tform_child.position.z = x, y, z
        e.parent_tform_child.rotation.w = 1.0
    edge('vision', '')
    edge('body', 'vision', 3.0, 2.0, 0.0)
    edge('grid', 'vision', 1.0, 0.0, 0.0)
    if with_gpe:
        edge('gpe', 'vision', 3.0, 2.0, gpe_z)
    return snap


def grid_proto(with_gpe):
    n = 16
    lg = local_grid_pb2.LocalGridResponse(local_grid_type_name='obstacle_distance')
    g = lg.local_grid
    g.extent.cell_size, g.extent.num_cells_x, g.extent.num_cells_y = 0.03, n, n
    g.cell_format = local_grid_pb2.LocalGrid.CELL_FORMAT_INT16
    g.cell_value_scale, g.cell_value_offset = 0.001, 0.0
    g.encoding = local_grid_pb2.LocalGrid.ENCODING_RAW
    g.data = np.full(n * n, 500, np.int16).tobytes()
    g.frame_name_local_grid_data = 'grid'
    g.transforms_snapshot.CopyFrom(snapshot(with_gpe))
    return lg


class StateClient:
    def __init__(self):
        self.calls = 0

    def get_robot_state(self, timeout=None):
        self.calls += 1
        st = robot_state_pb2.RobotState()
        st.kinematic_state.transforms_snapshot.CopyFrom(snapshot(True))
        return st


def run(switch, with_gpe):
    off = ground_from_grid.apply() if switch else (lambda: None)
    ground_from_grid.COUNTS.update(grid=0, robot_state=0)
    lg = spot_grid.LocalGrid.__new__(spot_grid.LocalGrid)
    lg._warned_grid_yaw, lg.rejected_scans = False, 0
    lg._fetch_layers = lambda types, timeout=None: [grid_proto(with_gpe)]
    client = StateClient()
    grids, _proto, _ = lg.return_local_grid(['obstacle_distance'], client, max_attempts=1, timeout=1.0)
    off()
    od = grids['obstacle_distance']
    return od['pts'], od['values'], client.calls, dict(ground_from_grid.COUNTS) if switch else None


def main():
    print("== variant off: robot state request ==")
    pts0, vals0, calls, cnt = run(False, True)
    check(calls == 1, f"one robot state request ({calls})")
    check(np.allclose(pts0[:, 2], GROUND_Z), f"points at the ground height ({pts0[0, 2]:.3f})")
    check(np.allclose(vals0, 0.5), "distances decoded")

    print("== variant on, the grid carries 'gpe': no request ==")
    pts1, vals1, calls, cnt = run(True, True)
    check(calls == 0, f"no robot state request ({calls})")
    check(np.allclose(pts1, pts0), "same points as with the request")
    check(cnt == {'grid': 1, 'robot_state': 0}, f"counted ({cnt})")

    print("== variant on, the grid without 'gpe': the request ==")
    pts2, _, calls, cnt = run(True, False)
    check(calls == 1, f"one robot state request ({calls})")
    check(np.allclose(pts2, pts0), "same points")
    check(cnt == {'grid': 0, 'robot_state': 1}, f"counted ({cnt})")

    print(f"\n{'ALL OK' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
