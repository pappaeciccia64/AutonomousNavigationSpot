"""
The serpentine the mission wants, for the viewers (live_viewer, mission_viewer): the goal points
in visiting order (mission/serpentine.serpentine_points, the same function the mission uses),
rebuilt from a PRM view (*_vis.npz: env_cells, env_cell_size, env_origin_yaw, env_start_cell),
and the points the mission took as goals ([SERPENTINE] Goal: point k of n, in the log).

Drawn only for the missions whose log says "[CONFIG] Goals: serpentine".
"""
import os
import re
import sys
from types import SimpleNamespace

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # project folder
if HERE not in sys.path:
    sys.path.insert(0, HERE)

GOALS_RE = re.compile(r'\[CONFIG\] Goals: (\w+)')
POINT_RE = re.compile(r'\[SERPENTINE\] Goal: point (\d+) of (\d+)')
COLOR = 'darkviolet'


def points_from_view(vd):
    """(N, 2) array of the serpentine points in visiting order (world frame), from a PRM view;
    None if the view has no mission grid."""
    if vd is None or 'env_cells' not in vd or 'env_start_cell' not in vd:
        return None
    cells = np.asarray(vd['env_cells'], dtype=float).reshape(-1, 4)
    r0, c0 = (int(v) for v in np.asarray(vd['env_start_cell']).ravel()[:2])
    k = np.flatnonzero((cells[:, 0] == r0) & (cells[:, 1] == c0)) if len(cells) else []
    if not len(k):
        return None
    from spot_explorer.mission import serpentine        # lazy: only for serpentine missions
    env = SimpleNamespace(
        cell_size=float(np.asarray(vd['env_cell_size'])), start_cell=(r0, c0),
        rows=int(cells[:, 0].max()) + 1, cols=int(cells[:, 1].max()) + 1,
        origin_x=float(cells[k[0], 2]), origin_y=float(cells[k[0], 3]),
        origin_yaw=float(np.asarray(vd.get('env_origin_yaw', 0.0))))
    return np.array(serpentine.serpentine_points(env), dtype=float).reshape(-1, 2)


def read_log(path):
    """(goal source, [(hh:mm:ss, point index from 0), ...]) from a mission log; (None, []) if
    the log is not there."""
    mode, chosen = None, []
    if not os.path.exists(path):
        return mode, chosen
    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            m = GOALS_RE.search(line)
            if m:
                mode = m.group(1)
            m = POINT_RE.search(line)
            if m:
                chosen.append((line[:8], int(m.group(1)) - 1))
    return mode, chosen


def draw(ax, pts, chosen=(), current=None, zorder=3):
    """The wanted trajectory: dashed line through the points in order, the points numbered from 1;
    filled = taken as a goal, ringed = the current goal point."""
    if pts is None or not len(pts):
        return
    ax.plot(pts[:, 0], pts[:, 1], '--', color=COLOR, lw=1.3, alpha=0.75, zorder=zorder,
            label='wanted serpentine')
    done = np.zeros(len(pts), bool)
    for i in chosen:
        if 0 <= i < len(pts):
            done[i] = True
    ax.plot(pts[~done, 0], pts[~done, 1], 'o', mfc='white', mec=COLOR, ms=6, mew=1.2, zorder=zorder)
    ax.plot(pts[done, 0], pts[done, 1], 'o', color=COLOR, ms=6, zorder=zorder,
            label='serpentine point taken as goal')
    if current is not None and 0 <= current < len(pts):
        ax.plot(*pts[current], 'o', mfc='none', mec=COLOR, ms=14, mew=2.2, zorder=zorder + 1)
    for i, (x, y) in enumerate(pts):
        ax.annotate(str(i + 1), (x, y), xytext=(4, 4), textcoords='offset points', fontsize=6.5,
                    color=COLOR, zorder=zorder, clip_on=True)
