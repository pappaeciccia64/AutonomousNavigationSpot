"""
bench_graph.py -- look at the possible mission graphs, without the robot, and pick one.

    python3 tools/bench_graph.py

By default it uses THE SAME parameters as the mission (config.py): area, start position, edges,
density and seed of the random nodes. It makes an image with the random distributions side by
side (same area, same edges, same density, same seed), a table with nodes, edges, mean degree
and coverage, and opens it. In the terminal it prints the [GRAPH] summary of each graph, as in
the mission log, and at the end HOW TO USE IN A MISSION each of the graphs shown.

Every graph has the fixed nodes on the points of the area (mission/area.py, every 2 m) plus
the random ones. Until 03-12-2026 there was also the lattice graph: in git, commit af95d6d.

To try different values without touching config.py, change the TEST block below
(None = the value from config.py). They only apply to the image.

The graph is relative to the robot's pose at power-on: same parameters and same seed give
the same graph, in the same position relative to the starting point.

With options, one graph or one comparison at a time (cli), without the TEST block:
    python3 tools/bench_graph.py --distribution poisson --density 5 --seed 7 --preview p.png
    python3 tools/bench_graph.py --compare-methods methods.png --seed 7 --zoom -2 2 -2 2
    python3 tools/bench_graph.py --length 14 --width 14 --start centre --preview p.png
    python3 tools/bench_graph.py --compare-density --seed 7
"""
import math
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # the spot_explorer package

from spot_explorer.mission.area import START_POSITIONS, MissionArea, start_name
from spot_explorer.planning.mission_graph import build_mission_graph
from spot_explorer.planning.graph_nodes import RANDOM_DISTRIBUTIONS, draw_seed
from spot_explorer import config as P

# ======================================================================================
# TEST: None = as in config.py
# ======================================================================================
# Area: length (ahead of the robot) x width (to its left), in metres, and where the robot is.
LENGTH_M = None             # config.MISSION_LENGTH_M
WIDTH_M = None              # config.MISSION_WIDTH_M
START = None                # config.MISSION_START_POSITION

# Edges: all pairs of nodes between EDGE_MIN_M and EDGE_MAX_M apart.
EDGE_MIN_M = None            # config.PRM_MIN_EDGE_M
EDGE_MAX_M = None            # config.PRM_MAX_EDGE_M

# Random nodes: nodes per m2 and seed. Seed None (also in config.py) = drawn at random: it is
# written in the image title and at the end, to rebuild the same graph in a mission.
NODE_DENSITY_M2 = None       # config.MISSION_RANDOM_DENSITY
SEED = None                  # config.MISSION_RANDOM_SEED

# Which distributions to compare: remove the ones you don't want to see.
METHODS = list(RANDOM_DISTRIBUTIONS)

# Region to draw: None = the whole area; or (x_min, x_max, y_min, y_max) in metres,
# with the robot at (0, 0), x forward and y to the left. Example: (-2, 2, -2, 2).
ZOOM = None

# Image to save, and whether to open it at the end.
IMAGE = 'graphs.png'
OPEN = True
# ======================================================================================


def mission_area(length_m, width_m, start):
    """The area with its frame on the origin (the graph in the area frame)."""
    return MissionArea.for_start(length_m, width_m, start)


def compare_density(env, densities=(2, 3, 4, 5, 6, 8, 9, 12, 16), seed=None, **kw):
    """Table of nodes/edges/coverage as the density varies: serves to choose it by the numbers."""
    seed = draw_seed() if seed is None else int(seed)
    print(f"Area {env.describe()}, seed {seed}")
    print(f"{'density':>8}{'nodes':>7}{'edges':>8}{'degree':>7}{'cover.max':>11}{'cover.95':>10}"
          f"{'conn.':>7}{'short':>7}")
    out = []
    for d in densities:
        mg = build_mission_graph(env, density_per_m2=float(d), seed=seed, verbose=False, **kw)
        out.append(mg.describe())
        print(f"{d:>8g}{mg.n_nodes:>7}{mg.n_edges:>8}{mg.degrees.mean():>7.1f}"
              f"{mg.covering[0]:>11.2f}{mg.covering[1]:>10.2f}"
              f"{('yes' if mg.is_connected else 'NO'):>7}{mg.n_short_pairs:>7}")
    return out


def compare_methods_png(path, env, zoom=(-2.0, 2.0, -2.0, 2.0), seed=None,
                        methods=RANDOM_DISTRIBUTIONS, verbose=False, **kw):
    """
    The random distributions side by side, with the same parameters (area, edges, density)
    and the same seed, to see the difference at a glance. At the end the table: nodes, edges,
    mean degree, maximum and 95% coverage. zoom None = the whole area. Seed None = drawn at
    random, written in the title. verbose: also print the [GRAPH] summary of every graph.
    Returns (path, graphs).
    """
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    seed = draw_seed() if seed is None else int(seed)
    kw.pop('distribution', None)
    graphs = []
    for m in methods:
        if verbose:
            print(f"\n--- {m}")
        graphs.append(build_mission_graph(env, distribution=m, seed=seed, verbose=verbose, **kw))
    n_cols = 3 if len(graphs) >= 3 else len(graphs) + 1
    n_rows = int(math.ceil((len(graphs) + 1) / n_cols))
    if zoom:
        panel_w, panel_h = 5.6, 5.6
    else:                          # whole area: panels with the mission proportions
        panel_w, panel_h = 6.4, max(3.0, 6.4 * env.width / env.length) + 1.0
    fig, axes = plt.subplots(n_rows, n_cols, figsize=(panel_w * n_cols, panel_h * n_rows + 0.8),
                             squeeze=False)
    for k, (ax, mg) in enumerate(zip(axes.ravel(), graphs)):
        # Grey edges, lighter and thinner when there are many; highlighted those leaving
        # the starting node: it shows which neighbours are linked.
        many = mg.n_edges > 20000
        mg.draw(ax, zoom=zoom, legend=(k == 0), title_size=10,
                edge_color='0.88' if many else '0.70', edge_width=0.2 if many else 0.35,
                highlight=mg.origin_node_id)
    for ax in axes.ravel()[len(graphs) + 1:]:
        ax.axis('off')
    # Panel after the last graph: the table of numbers.
    ax = axes.ravel()[len(graphs)]
    ax.axis('off')
    rows = [[mg.distribution, f"{mg.n_nodes}", f"{mg.n_fixed}", f"{mg.n_edges}",
             f"{mg.degrees.mean():.1f}", f"{mg.covering[0]:.2f}", f"{mg.covering[1]:.2f}"]
            for mg in graphs]
    tab = ax.table(cellText=rows, colLabels=['distribution', 'nodes', 'of which\nfixed', 'edges',
                                             'mean\ndegree', 'coverage\nmaximum [m]',
                                             '95% of area\nwithin [m]'],
                   loc='center', cellLoc='center')
    tab.auto_set_font_size(False)
    tab.set_fontsize(10)
    tab.auto_set_column_width(list(range(7)))
    tab.scale(1.0, 2.4)
    g0 = graphs[0]
    fig.suptitle(f"Area {env.length:g} x {env.width:g} m (robot {env.start}), edges "
                 f"{g0.min_edge_m:g}-{g0.reach_m:g} m, {g0.density_per_m2:.2f} nodes/m2, seed {seed}"
                 + (f" -- region x {zoom[0]:g}..{zoom[1]:g}, y {zoom[2]:g}..{zoom[3]:g} m"
                    if zoom else ""), fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.96), h_pad=3.0)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path, graphs


def cli():
    """The command-line options (see the top of this file)."""
    import argparse
    p = argparse.ArgumentParser(description="Mission graph for Spot")
    p.add_argument('--length', type=float, default=P.MISSION_LENGTH_M,
                   help=f"area length in m, ahead of the robot (default {P.MISSION_LENGTH_M:g})")
    p.add_argument('--width', type=float, default=P.MISSION_WIDTH_M,
                   help=f"area width in m, to the robot's left (default {P.MISSION_WIDTH_M:g})")
    p.add_argument('--start', type=start_name, default=P.MISSION_START_POSITION,
                   help=f"where the robot is in the area: {', '.join(START_POSITIONS)} "
                        f"(default {P.MISSION_START_POSITION})")
    p.add_argument('--distribution', choices=RANDOM_DISTRIBUTIONS, default=P.MISSION_RANDOM_DISTRIBUTION,
                   help=f"random nodes: distribution (default {P.MISSION_RANDOM_DISTRIBUTION})")
    p.add_argument('--density', type=float, default=P.MISSION_RANDOM_DENSITY,
                   help=f"random nodes: nodes per m2 (default {P.MISSION_RANDOM_DENSITY:g})")
    p.add_argument('--seed', type=int, default=P.MISSION_RANDOM_SEED,
                   help="random nodes: seed (default: drawn at random and written in the summary)")
    p.add_argument('--min-dist', type=float, default=P.MISSION_POISSON_MIN_DIST_M,
                   help="poisson nodes: minimum distance between nodes in m (default 0.75/sqrt(density))")
    p.add_argument('--min-edge', type=float, default=P.PRM_MIN_EDGE_M)
    p.add_argument('--max-edge', type=float, default=P.PRM_MAX_EDGE_M)
    p.add_argument('--radius', type=float, default=P.PRM_CONNECTION_RADIUS_M)
    p.add_argument('--margin', type=float, default=0.0, help="margin from the border in m")
    p.add_argument('--preview', metavar='PNG', help="save a drawing of the graph")
    p.add_argument('--zoom', type=float, nargs=4, metavar=('XMIN', 'XMAX', 'YMIN', 'YMAX'),
                   help="region of the drawing, in area coordinates (robot at (0, 0))")
    p.add_argument('--compare-density', action='store_true', help="density table")
    p.add_argument('--compare-methods', metavar='PNG',
                   help="the random distributions side by side in a PNG "
                        "(same parameters and seed; region --zoom, default -2 2 -2 2)")
    a = p.parse_args()

    env = mission_area(a.length, a.width, a.start)
    common = dict(min_edge_length=a.min_edge, max_edge_length=a.max_edge, connection_radius=a.radius,
                  border_margin_m=a.margin, poisson_min_dist_m=a.min_dist)
    if a.compare_methods:
        path, _graphs = compare_methods_png(
            a.compare_methods, env, zoom=tuple(a.zoom) if a.zoom else (-2.0, 2.0, -2.0, 2.0),
            seed=a.seed, density_per_m2=a.density, **common)
        print(f"[GRAPH] comparison saved in {path}")
        return
    if a.compare_density:
        compare_density(env, seed=a.seed, distribution=a.distribution, **common)
        return
    mg = build_mission_graph(env, distribution=a.distribution, density_per_m2=a.density, seed=a.seed,
                             **common)
    if a.preview:
        print(f"[GRAPH] drawing saved in "
              f"{mg.preview_png(a.preview, zoom=tuple(a.zoom) if a.zoom else None)}")


def _choice(value, mission):
    return mission if value is None else value


def main():
    length = _choice(LENGTH_M, P.MISSION_LENGTH_M)
    width = _choice(WIDTH_M, P.MISSION_WIDTH_M)
    start = start_name(_choice(START, P.MISSION_START_POSITION))
    e_min = _choice(EDGE_MIN_M, P.PRM_MIN_EDGE_M)
    e_max = _choice(EDGE_MAX_M, P.PRM_MAX_EDGE_M)
    density = _choice(NODE_DENSITY_M2, P.MISSION_RANDOM_DENSITY)
    seed = _choice(SEED, P.MISSION_RANDOM_SEED)
    if seed is None:
        seed = draw_seed()
    env = mission_area(length, width, start)
    print(f"Area {env.describe()}, edges {e_min:g}-{e_max:g} m, density {density:g}, seed {seed}"
          + ("" if all(v is None for v in (LENGTH_M, WIDTH_M, START, EDGE_MIN_M, EDGE_MAX_M,
                                           NODE_DENSITY_M2))
             else "  (some values from the TEST block, not from config.py)"))

    path, graphs = compare_methods_png(
        IMAGE, env, zoom=ZOOM, seed=seed, methods=METHODS, verbose=True,
        min_edge_length=e_min, max_edge_length=e_max, density_per_m2=density)

    # How to use each graph in a mission
    area = ((length, width, start) != (P.MISSION_LENGTH_M, P.MISSION_WIDTH_M,
                                       start_name(P.MISSION_START_POSITION)))
    edges = (e_min, e_max) != (P.PRM_MIN_EDGE_M, P.PRM_MAX_EDGE_M)
    print("\nTO USE ONE OF THESE GRAPHS IN A MISSION")
    if edges:
        print("  (edges different from config.py: PRM_MIN_EDGE_M / PRM_MAX_EDGE_M must be changed too)")
    extra = f" --length {length:g} --width {width:g} --start {start}" if area else ""
    for g in graphs:
        print(f"  {g.distribution}:")
        print(f"    in config.py:     MISSION_RANDOM_DISTRIBUTION = '{g.distribution}'   "
              f"MISSION_RANDOM_DENSITY = {g.density_per_m2:g}   MISSION_RANDOM_SEED = {seed}")
        print(f"    or just once:     python3 run_mission.py --distribution {g.distribution} "
              f"--density {g.density_per_m2:g} --seed {seed}{extra}")
    if P.MISSION_RANDOM_SEED is None:
        print("  Careful: in config.py the seed is None, i.e. new at every mission. To "
              "get in a mission a random graph seen here you need its seed.")

    print(f"\nImage saved in {os.path.abspath(path)}")
    if OPEN:
        try:
            subprocess.Popen(['xdg-open', path], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
        except OSError:
            print("Cannot open it from here: open it by hand.")


if __name__ == '__main__':
    cli() if len(sys.argv) > 1 else main()
