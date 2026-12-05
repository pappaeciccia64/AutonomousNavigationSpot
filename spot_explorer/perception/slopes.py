"""Edge slope from the local plane (longitudinal and lateral), live and from the terrain map.
The old estimate, height differences over a 0.48 m base, is in varianti/tools/slope_baseline.py."""
import numpy as np
from spot_explorer.perception.geometry import ROBOT_HALF_LENGTH_M
SLOPE_THRESHOLD = 0.6       # gradient (tan of slope): tan(28deg)=~0.53, tan(25deg)=~0.46
FRONTIER_SLOPE_MIN_LENGTH_M = 0.50   # below this length the slope cannot be estimated

# Weight of the LATERAL slope (roll) relative to the longitudinal one in the edge cost
# (beta_lateral = beta * this). 1.0 = same weight. Does not discard edges: it only serves to
# prefer, between two accepted edges, the one less exposed to roll.
LATERAL_SLOPE_COST_MULTIPLIER = 1.0

# How close to SLOPE_THRESHOLD counts as "near the limit" in the logs and in the diagnostic
# saves. Does not affect any decision.
NEAR_THRESHOLD_MARGIN_FRACTION = 0.15

# =========================================================================
#   SLOPE_BASELINE_M: HALF base of the per-cell height difference of the scan
#     (spot_grid.compute_gradient_and_roughness): ~0.48 m, about one step. On a shorter
#     base the face of a piece of furniture would give huge slopes.
#   LATERAL_SLICE_HALF_WIDTH_M: half width of the lateral slice of the old estimate, still
#     the margin around an edge in the graph update and in the slope cache.
#   MIN_ARC_SAMPLE_FRACTION: minimum fraction of samples with data for the edge to have a
#     slope (has_data); below it, the edge is "without data", which does not mean flat.
#   ARC_BODY_EXTENSION_M: half a body: the robot standing on a node has its legs 0.55 m
#     ahead and behind. The plane window already covers it (PLANE_EDGE_HALF_WINDOW_M).
# =========================================================================
SLOPE_BASELINE_M = 0.25
LATERAL_SLICE_HALF_WIDTH_M = 0.30
MIN_ARC_SAMPLE_FRACTION = 0.5
ARC_BODY_EXTENSION_M = ROBOT_HALF_LENGTH_M


def _gather_heights(terrain_2d, grid_origin_x, grid_origin_y, cell_size, xs, ys, valid_2d=None):
    """
    Grid heights at positions (xs, ys), arrays of any shape.

    Returns (heights, inside): where there is no data the height is NaN and the sample
    stays in its place (it is not compacted away, which would invent slopes between points
    that are not close). With valid_2d the samples on unreliable cells are NaN like those
    outside the grid, and `inside` means "inside and reliable". Uses np.floor and not int(),
    which gets the cell wrong for negative coordinates.
    """
    num_rows, num_cols = terrain_2d.shape
    cols = np.floor((xs - grid_origin_x) / cell_size).astype(np.int64)
    rows = np.floor((ys - grid_origin_y) / cell_size).astype(np.int64)
    inside = (rows >= 0) & (rows < num_rows) & (cols >= 0) & (cols < num_cols)
    out = np.full(np.shape(xs), np.nan, dtype=np.float64)
    if valid_2d is not None:
        ok = inside.copy()
        ok[inside] = np.asarray(valid_2d, dtype=bool)[rows[inside], cols[inside]]
        inside = ok
    if np.any(inside):
        out[inside] = terrain_2d[rows[inside], cols[inside]]
    return out, inside


def p90(values):
    """
    90th percentile, identical to float(np.percentile(values, 90)) (linear interpolation)
    for finite values, but without the fixed cost of np.percentile, which is called very
    often here.
    """
    a = np.asarray(values, dtype=np.float64).ravel()
    n = a.size
    if n == 1:
        return float(a[0])
    v = (n - 1) * 0.9
    lo = int(np.floor(v))
    hi = min(lo + 1, n - 1)
    part = np.partition(a, (lo, hi)) if hi != lo else np.partition(a, lo)
    x0, x1 = float(part[lo]), float(part[hi])
    t = v - lo
    d = x1 - x0
    return x1 - d * (1.0 - t) if t >= 0.5 else x0 + d * t


# =========================================================================
# Slope from a local plane
#
# Instead of height differences on a base along the edge, the plane that best fits the
# heights in a window of 2 * PLANE_HALF_WINDOW_M around each cell (least squares, reliable
# cells only): its gradient gives the slope in any direction at once, along the edge
# (pitch) and across it (roll). The window does not depend on the length of the edge (a
# 0.30 m edge is measured like a long one), all the cells of the window count (not two
# samples at the ends of a base) and an unreliable cell only lowers the weight.
# plane_gradient_field computes the whole grid at a fixed cost per cell, with integral
# images (cumulative sums), whatever the window.
# =========================================================================
PLANE_HALF_WINDOW_M = 0.25
PLANE_MIN_VALID_FRACTION = 0.5
# Slope of the PRM edges, of the frontier and of the global map: the plane fitted in a square
# window as long as the body (PLANE_EDGE_HALF_WINDOW_M = half body length) at every position of
# the robot centre between the two nodes, 90th percentile of those; the window already covers
# the body, so the values "with the body" are the same. The plane is closer to the slope the
# robot's body and legs measure than the height differences on a base.
# The veto stays SLOPE_THRESHOLD (Spot's limit, ~30 deg).
PLANE_EDGE_HALF_WINDOW_M = ROBOT_HALF_LENGTH_M


def _box_sum(a, k):
    """Sum of a over the (2k+1) x (2k+1) window centred on each cell (zero outside)."""
    p = np.pad(a, k + 1, mode='constant')
    c = p.cumsum(0).cumsum(1)
    n = 2 * k + 1
    out = c[n:, n:] - c[:-n, n:] - c[n:, :-n] + c[:-n, :-n]
    return out[:a.shape[0], :a.shape[1]]


def plane_gradient_field(terrain_2d, valid_2d, cell_size, half_window_m=PLANE_HALF_WINDOW_M,
                         min_valid_fraction=PLANE_MIN_VALID_FRACTION):
    """
    Gradient (dz/dx, dz/dy) of the least-squares plane around every cell of the grid, x along
    the columns and y along the rows (as the grid origin). NaN where the window has fewer than
    min_valid_fraction reliable cells. Returns (gx, gy, fraction of reliable cells).
    """
    z = np.asarray(terrain_2d, dtype=np.float64)
    w = np.isfinite(z) if valid_2d is None else (np.asarray(valid_2d, dtype=bool) & np.isfinite(z))
    w = w.astype(np.float64)
    zz = np.where(w > 0, z, 0.0)
    k = max(1, int(round(half_window_m / cell_size)))
    rows, cols = np.indices(z.shape, dtype=np.float64)
    # Coordinates relative to the cell, so the sums stay small: u = col - c0, v = row - r0
    # in the window; with the sums of the absolute indices and the centre subtracted later.
    s1 = _box_sum(w, k)
    su, sv = _box_sum(w * cols, k), _box_sum(w * rows, k)
    suu, svv, suv = _box_sum(w * cols * cols, k), _box_sum(w * rows * rows, k), _box_sum(w * cols * rows, k)
    sz, suz, svz = _box_sum(zz, k), _box_sum(zz * cols, k), _box_sum(zz * rows, k)
    frac = s1 / float((2 * k + 1) ** 2)
    with np.errstate(invalid='ignore', divide='ignore'):
        mu, mv, mz = su / s1, sv / s1, sz / s1
        cuu, cvv, cuv = suu / s1 - mu * mu, svv / s1 - mv * mv, suv / s1 - mu * mv
        cuz, cvz = suz / s1 - mu * mz, svz / s1 - mv * mz
        det = cuu * cvv - cuv * cuv
        gx = (cvv * cuz - cuv * cvz) / det / cell_size
        gy = (cuu * cvz - cuv * cuz) / det / cell_size
    bad = (frac < min_valid_fraction) | ~np.isfinite(gx) | ~np.isfinite(gy) | (np.abs(det) < 1e-6)
    gx[bad] = np.nan
    gy[bad] = np.nan
    return gx, gy, frac


def plane_slope_along(gx, gy, grid_origin_x, grid_origin_y, cell_size, x1, y1, x2, y2,
                      body_ext_m=0.0, min_sample_fraction=MIN_ARC_SAMPLE_FRACTION):
    """
    Slope of the edge (x1, y1) -> (x2, y2) on a plane gradient field: one sample per cell
    along the edge (extended by body_ext_m at both ends), longitudinal = |gradient . direction|,
    lateral = |gradient . perpendicular|, each summarized with the 90th percentile. Returns (long, lat, has_data), as tangents. The same
    computation as plane_slope_profiles_batch, on one edge.
    """
    d = float(np.hypot(x2 - x1, y2 - y1))
    if d >= 1e-6 and body_ext_m > 0:
        ux, uy = (x2 - x1) / d, (y2 - y1) / d
        x1, y1, x2, y2 = x1 - ux * body_ext_m, y1 - uy * body_ext_m, x2 + ux * body_ext_m, y2 + uy * body_ext_m
    r = plane_slope_profiles_batch(gx, gy, grid_origin_x, grid_origin_y, cell_size, [x1], [y1], [x2], [y2],
                                   min_sample_fraction)[0]
    return float(r[0]), float(r[1]), bool(r[2])


def plane_slope_profile(gx, gy, grid_origin_x, grid_origin_y, cell_size, x1, y1, x2, y2,
                        body_ext_m=0.0):
    """The slope profile of an edge on a plane gradient field: the robot centre from node to
    node, the window already covering the body. 3 values (long, lat, has), or 6 with
    body_ext_m > 0, the body ones equal to the others."""
    lo, la, has = plane_slope_along(gx, gy, grid_origin_x, grid_origin_y, cell_size, x1, y1, x2, y2)
    if body_ext_m > 0:
        return lo, la, has, lo, la, has
    return lo, la, has


def _p90_rows_nan(m):
    """90th percentile of every row ignoring the NaN, as p90 (linear interpolation); 0 for a
    row without values."""
    k = np.count_nonzero(np.isfinite(m), axis=1)
    srt = np.sort(m, axis=1)                    # NaN go to the end
    v = np.maximum(k - 1, 0) * 0.9
    lo = np.floor(v).astype(np.int64)
    hi = np.minimum(lo + 1, np.maximum(k - 1, 0))
    rows = np.arange(m.shape[0])
    x0, x1 = srt[rows, lo], srt[rows, hi]
    out = x0 + (x1 - x0) * (v - lo)
    return np.where(k > 0, out, 0.0)


def grid_lookup(gx, gy, grid_origin_x, grid_origin_y, cell_size):
    """lookup(xs, ys) -> (gx, gy) on a gradient field of a grid (NaN outside)."""
    num_rows, num_cols = gx.shape

    def lookup(xs, ys):
        c = np.floor((xs - grid_origin_x) / cell_size).astype(np.int64)
        r = np.floor((ys - grid_origin_y) / cell_size).astype(np.int64)
        inside = (r >= 0) & (r < num_rows) & (c >= 0) & (c < num_cols)
        g_x = np.full(np.shape(xs), np.nan)
        g_y = np.full(np.shape(xs), np.nan)
        g_x[inside], g_y[inside] = gx[r[inside], c[inside]], gy[r[inside], c[inside]]
        return g_x, g_y
    return lookup


def plane_slope_profiles_batch(gx, gy, grid_origin_x, grid_origin_y, cell_size, x1, y1, x2, y2,
                               min_sample_fraction=MIN_ARC_SAMPLE_FRACTION):
    """plane_slope_profile for many edges at once (arrays): rows (long, lat, has, long, lat,
    has), the last three "with the body" (equal to the first three)."""
    return plane_slope_profiles_lookup(grid_lookup(gx, gy, grid_origin_x, grid_origin_y, cell_size),
                                       cell_size, x1, y1, x2, y2, min_sample_fraction)


def plane_slope_samples(lookup, cell_size, x1, y1, x2, y2, min_sample_fraction=MIN_ARC_SAMPLE_FRACTION):
    """
    The sampling of the plane slope along edges (arrays): one sample per cell from (x1, y1) to
    (x2, y2), the gradient read by lookup(xs, ys) -> (gx, gy) (NaN where none). Returns
    (lon, lat, has): |slope along| and |slope across| per sample (rows = edges, NaN where no
    value or beyond the edge), has = enough samples with a value (min_sample_fraction).
    Summarized by plane_slope_profiles_lookup (90th percentile).
    """
    x1, y1, x2, y2 = (np.asarray(v, dtype=np.float64) for v in (x1, y1, x2, y2))
    dx, dy = x2 - x1, y2 - y1
    dist = np.hypot(dx, dy)
    good = dist >= 1e-6
    ux, uy = np.where(good, dx / np.where(good, dist, 1.0), 0.0), np.where(good, dy / np.where(good, dist, 1.0), 0.0)
    n = np.maximum(2, np.ceil(dist / cell_size).astype(np.int64) + 1)
    m = int(n.max())
    j = np.arange(m)[None, :]
    used = j < n[:, None]
    s = np.where(used, j / np.maximum(n[:, None] - 1, 1) * dist[:, None], 0.0)
    xs, ys = x1[:, None] + ux[:, None] * s, y1[:, None] + uy[:, None] * s
    g_x, g_y = lookup(xs, ys)
    ok = used & np.isfinite(g_x) & np.isfinite(g_y)
    has = good & (ok.sum(axis=1) >= min_sample_fraction * n)
    lon = np.where(ok, np.abs(g_x * ux[:, None] + g_y * uy[:, None]), np.nan)
    lat = np.where(ok, np.abs(-g_x * uy[:, None] + g_y * ux[:, None]), np.nan)
    return lon, lat, has


def plane_slope_profiles_lookup(lookup, cell_size, x1, y1, x2, y2, min_sample_fraction=MIN_ARC_SAMPLE_FRACTION):
    """Rows (long, lat, has, long, lat, has) of the edges (arrays): the samples of
    plane_slope_samples, 90th percentile of each component; 0 without enough samples."""
    e = np.size(x1)
    out = np.zeros((e, 6))
    if e == 0:
        return out
    lon, lat, has = plane_slope_samples(lookup, cell_size, x1, y1, x2, y2, min_sample_fraction)
    p_lon = np.where(has, _p90_rows_nan(lon), 0.0)
    p_lat = np.where(has, _p90_rows_nan(lat), 0.0)
    out[:, 0], out[:, 1], out[:, 2] = p_lon, p_lat, has
    out[:, 3], out[:, 4], out[:, 5] = p_lon, p_lat, has
    return out
