"""
graph_nodes.py -- the nodes and the geometric pairs of the mission graph (see mission_graph.py):
random nodes over the mission area, the measured coverage, the connected components.

THE NODES
  The fixed nodes first: the points of the mission area (mission/area.py, every 2 m, the robot
  at power-on on one of them), which are also the serpentine goals; then random nodes over the
  area with one of these distributions, P.MISSION_RANDOM_DENSITY nodes per m^2:
    'uniform'   independent uniform points: the classic PRM, with holes and clumps;
    'poisson'    Poisson-disk: uniform points discarded if closer than a minimum distance
                 to a node already placed (P.MISSION_POISSON_MIN_DIST_M; None = 0.75/sqrt(density),
                 which lets the requested density be reached): no clumps;
    'jittered' the area divided into squares of 1/density m^2, one random point in each
                 (a few squares removed or points added at random to reach the exact
                 number): no area stays empty for more than one square;
    'halton'     Halton sequence in bases 2 and 3, quasi-random and very uniform; the
                 seed shifts it (Cranley-Patterson rotation), so different seeds give
                 different sets.
  The edges link every pair of nodes between min_edge_length and
  min(max_edge_length, connection_radius) apart.
  SEED: a fixed P.MISSION_RANDOM_SEED repeats the same graph bit for bit; None = a seed drawn
  at random. In both cases the seed used goes into the log ([GRAPH] Random nodes line) and into
  mission_summary.json, so the mission can be repeated.

ALIASING -- the limit to know
  If a corridor falls where there is no node, it does not exist in the graph. The safe frontier
  requires geometry.FRONTIER_CLEARANCE_M = c from the centre line, so a usable corridor is at
  least 2c wide and the allowed centre lines are a strip (width - 2c) wide: a node falls in it
  if the coverage (the largest distance between a point of the area and the nearest node) is
  at most strip / 2. Guaranteed passage: 2c + 2 * coverage. The coverage of random nodes has
  no formula: it is measured on a dense grid and goes into the log.

Until 03-12-2026 there was also a rectangular LATTICE of nodes (MISSION_GRAPH_SAMPLING =
'lattice', spacing aligned to the cell side), unused since the random nodes became the default:
removed with the cells; it is in git history (commit af95d6d, planning/graph_nodes.py and
planning/mission_graph.py).
"""

import math
from collections import deque

import numpy as np

import random
from scipy.spatial import cKDTree


RANDOM_DISTRIBUTIONS = ('uniform', 'poisson', 'jittered', 'halton')


# ----------------------------------------------------------------------------------------

def draw_seed():
    """A new seed, when none was requested: 31 bits from the system."""
    return random.SystemRandom().randrange(2 ** 31)


def poisson_min_dist(density_per_m2):
    """
    Minimum Poisson-disk distance to reach the requested density. Scattering points at
    random with minimum distance r stops at about 0.70/r^2 points per m^2 (saturation);
    with r = 0.75/sqrt(density) saturation is at ~1.24 times the requested density, which
    stays reachable.
    """
    return 0.75 / math.sqrt(float(density_per_m2))


def _halton(n, base, start=1):
    """The first n terms of the van der Corput sequence in `base`, from index start."""
    out = np.zeros(n, dtype=np.float64)
    for k in range(n):
        i, f, x = start + k, 1.0, 0.0
        while i > 0:
            f /= base
            x += f * (i % base)
            i //= base
        out[k] = x
    return out


def _poisson_points(n_target, box, fixed_xy, min_dist, rng, max_tries_per_point=50):
    """
    Poisson-disk by dart throwing: uniform points in the rectangle, discarded if closer than
    min_dist to a point already placed (the fixed nodes included). Stops at n_target points or
    when the failed attempts in a row become too many (area saturated). A helper grid with
    side min_dist/sqrt(2) holds at most one point per box, so every check only looks at the
    5 x 5 boxes around.
    """
    x0, x1, y0, y1 = box
    h = min_dist / math.sqrt(2.0)
    nx, ny = max(1, int(math.ceil((x1 - x0) / h))), max(1, int(math.ceil((y1 - y0) / h)))
    grid = -np.ones((ny, nx), dtype=np.int64)
    pts = [tuple(p) for p in fixed_xy]
    r2 = min_dist * min_dist

    def box_of(x, y):
        return (min(ny - 1, max(0, int((y - y0) / h))), min(nx - 1, max(0, int((x - x0) / h))))

    for k, (x, y) in enumerate(pts):
        grid[box_of(x, y)] = k
    added, fails, limit = 0, 0, max_tries_per_point * max(1, n_target)
    while added < n_target and fails < limit:
        batch = rng.random((256, 2))
        for u, v in batch:
            x, y = x0 + u * (x1 - x0), y0 + v * (y1 - y0)
            gi, gj = box_of(x, y)
            ok = True
            for a in range(max(0, gi - 2), min(ny, gi + 3)):
                for b in range(max(0, gj - 2), min(nx, gj + 3)):
                    k = grid[a, b]
                    if k >= 0:
                        dx, dy = pts[k][0] - x, pts[k][1] - y
                        if dx * dx + dy * dy < r2:
                            ok = False
                            break
                if not ok:
                    break
            if not ok:
                fails += 1
                if fails >= limit:
                    break
                continue
            grid[gi, gj] = len(pts)
            pts.append((x, y))
            added += 1
            if added >= n_target:
                break
    return np.array(pts[len(fixed_xy):], dtype=np.float64).reshape(-1, 2)


def random_points(distribution, density_per_m2, box, fixed_xy, rng, min_dist=None):
    """
    The random nodes in the rectangle box = (x_min, x_max, y_min, y_max), without the fixed
    nodes (the points of the area), which poisson respects though. Returns (xy, note): note is a
    string for the log when the requested density was not reached.
    """
    x0, x1, y0, y1 = box
    w, h = x1 - x0, y1 - y0
    n = int(round(float(density_per_m2) * w * h))
    if distribution == 'uniform':
        u = rng.random((n, 2))
        return np.column_stack((x0 + u[:, 0] * w, y0 + u[:, 1] * h)), ""
    if distribution == 'jittered':
        side = 1.0 / math.sqrt(float(density_per_m2))
        nx, ny = max(1, int(round(w / side))), max(1, int(round(h / side)))
        hx, hy = w / nx, h / ny                   # squares covering the exact rectangle
        jj, ii = np.meshgrid(np.arange(nx), np.arange(ny))
        u = rng.random((ny * nx, 2))
        xy = np.column_stack((x0 + (jj.ravel() + u[:, 0]) * hx,
                              y0 + (ii.ravel() + u[:, 1]) * hy))
        # The squares are whole and do not always give exactly n points: the extra ones are
        # removed at random, or uniform points are added, so the total is the requested one.
        if len(xy) > n:
            xy = xy[np.sort(rng.choice(len(xy), n, replace=False))]
        elif len(xy) < n:
            e = rng.random((n - len(xy), 2))
            xy = np.vstack((xy, np.column_stack((x0 + e[:, 0] * w, y0 + e[:, 1] * h))))
        return xy, ""
    if distribution == 'halton':
        shift = rng.random(2)
        u = (np.column_stack((_halton(n, 2), _halton(n, 3))) + shift) % 1.0
        return np.column_stack((x0 + u[:, 0] * w, y0 + u[:, 1] * h)), ""
    if distribution == 'poisson':
        r = float(min_dist) if min_dist else poisson_min_dist(density_per_m2)
        xy = _poisson_points(n, box, fixed_xy, r, rng)
        note = ("" if len(xy) >= n else
                f"area saturated at {len(xy)} nodes out of {n} requested with minimum distance {r:.3f} m")
        return xy, note
    raise ValueError(f"unknown distribution {distribution!r}: one of {RANDOM_DISTRIBUTIONS}")


def radius_pairs(xy, min_edge_m, reach_m):
    """
    The node pairs between min_edge_m and reach_m apart, with the length, sorted by node. Returns (pairs, lengths, n_below_threshold).
    """
    found = cKDTree(xy).query_pairs(r=float(reach_m), output_type='ndarray')
    if len(found) == 0:
        return np.zeros((0, 2), np.int64), np.zeros(0), 0
    found = np.sort(found.astype(np.int64), axis=1)
    d = xy[found[:, 1]] - xy[found[:, 0]]
    lengths = np.sqrt(d[:, 0] * d[:, 0] + d[:, 1] * d[:, 1])
    keep = lengths >= float(min_edge_m) - 1e-12
    pairs, lengths = found[keep], lengths[keep]
    order = np.lexsort((pairs[:, 1], pairs[:, 0]))
    return pairs[order], lengths[order], int((~keep).sum())


def measured_covering(xy, box, step=0.05):
    """
    Measured coverage: (maximum, 95th percentile) of the distance between the points of a
    dense grid in the rectangle and the nearest node.
    """
    x0, x1, y0, y1 = box
    gx, gy = np.meshgrid(np.arange(x0, x1 + 1e-9, step), np.arange(y0, y1 + 1e-9, step))
    d, _ = cKDTree(xy).query(np.column_stack((gx.ravel(), gy.ravel())))
    return float(d.max()), float(np.percentile(d, 95))


def connected_components(n_nodes, pairs):
    """(components, size of the largest, isolated nodes). Geometry only: tells whether the
    DELIVERED graph is connected, before the terrain vetoes thin it out."""
    adj = [[] for _ in range(n_nodes)]
    for a, b in pairs:
        adj[int(a)].append(int(b))
        adj[int(b)].append(int(a))
    seen = np.zeros(n_nodes, dtype=bool)
    sizes = []
    for s in range(n_nodes):
        if seen[s]:
            continue
        seen[s] = True
        q, size = deque([s]), 0
        while q:
            u = q.popleft()
            size += 1
            for v in adj[u]:
                if not seen[v]:
                    seen[v] = True
                    q.append(v)
        sizes.append(size)
    return len(sizes), (max(sizes) if sizes else 0), int(sum(1 for a in adj if not a))
