#!/usr/bin/env python3
"""
The coverage of the mission area (exploration.Mission._seen_area_pct, _log_coverage) without
the robot.

    python3 tests/test_coverage.py

  1. the area seen counted on the raster (known_many) equals a reference count, point by point
     on the keys of the global map, on maps filled at random;
  2. a [COVERAGE] line every COVERAGE_STEP of growth and one at the end, coverage.csv written;
  3. the whole fake mission of tests/test_mission.py (world A): [COVERAGE] lines with the area
     growing, coverage.csv and the coverage in the progress of the summary, and the
     [PROGRESS] lines (one per goal done);
  4. what counts as seen (config.SEEN_RANGE_M, GlobalGrid.mark_seen / seen_many): None = the
     known cells, a range = only the cells observed that close to the robot.
"""
import contextlib
import csv
import io
import os
import re
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.dirname(HERE), HERE]

import numpy as np                                                 # noqa: E402
from spot_explorer.mission import area, exploration                # noqa: E402
from spot_explorer.perception import global_maps                   # noqa: E402
from spot_explorer.records import MISSION_CTX                      # noqa: E402

FAILS = []


def check(cond, msg):
    print(f"  [{'OK ' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def bare_mission(gm, length=10.0, width=8.0):
    env = area.MissionArea.for_start(length, width, 'bottom-right')
    env.set_origin(1.0, 1.0, 0.3)
    m = exploration.Mission.__new__(exploration.Mission)
    m.env, m.global_grid = env, type('G', (), {'global_occupancy_map': gm})()
    m._area_points, m._coverage, m._goals_done = None, [], 0
    return m


def reference_count(m, gm):
    keys = np.floor(m._area_points / gm.resolution).astype(int)
    return sum(1 for gx, gy in keys if (gx, gy) in gm.grid) / len(keys)


def unit():
    print("== the area seen: raster against the reference count ==")
    rng = np.random.default_rng(3)
    same = True
    for k in range(5):
        gm = global_maps.GlobalGrid(0.03)
        for _ in range(int(rng.integers(2000, 40000))):
            gm._set_state((int(rng.integers(-50, 400)), int(rng.integers(-50, 300))),
                          -1.0 if rng.random() < 0.2 else 1.0)
        m = bare_mission(gm)
        new = m._seen_area_pct()
        same &= abs(new - reference_count(m, gm)) < 1e-12
    check(same, "same fraction on 5 random maps")
    print("== [COVERAGE] lines and coverage.csv ==")
    folder = tempfile.mkdtemp(prefix="coverage_")
    MISSION_CTX['log_folder'] = folder
    m = bare_mission(global_maps.GlobalGrid(0.03))
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        for i, a in enumerate((0.10, 0.12, 0.16, 0.30, 0.31, 0.50)):
            m._log_coverage(a, float(i))
        m._log_coverage(0.52, 7.0, final=True)
    lines = [l for l in out.getvalue().splitlines() if l.startswith('[COVERAGE]')]
    seen = [int(v) for v in re.findall(r'area seen (\d+)%', out.getvalue())]
    check(seen == [10, 16, 30, 50, 52], f"a line every 5 points and the end ({seen})")
    check(lines[-1].startswith('[COVERAGE] End: area seen 52%'), "the final line")
    check('min to 95%' in lines[1], f"time to 95% estimated ({lines[1]})")
    rows = list(csv.DictReader(open(os.path.join(folder, 'coverage.csv'))))
    check(len(rows) == 5 and float(rows[-1]['seen_pct']) == 52.0, f"coverage.csv: {len(rows)} rows")
    MISSION_CTX.pop('log_folder', None)


def mission():
    print("== the whole fake mission, world A ==")
    import test_mission as M
    with contextlib.redirect_stdout(io.StringIO()):
        r = M.run(walls=M.WORLDS['A'], name='coverage')
    log = r['log']
    seen = [int(v) for v in re.findall(r'\[COVERAGE\] (?:End: )?area seen (\d+)%', log)]
    check(len(seen) >= 4 and seen == sorted(seen), f"[COVERAGE] lines, area growing ({seen})")
    check(re.search(r'\[COVERAGE\] End: area seen \d+%', log) is not None, "the final [COVERAGE] line")
    csvs = [os.path.join(dp, f) for dp, _, fs in os.walk(r['root']) for f in fs if f == 'coverage.csv']
    check(bool(csvs) and len(list(csv.DictReader(open(csvs[0])))) == len(seen), "coverage.csv, one row per line")
    lines = [l for l in log.splitlines() if '[PROGRESS]' in l and 'End' not in l]
    done = [int(re.search(r'goals done (\d+)', l).group(1)) for l in lines]
    check(done == sorted(set(done)), f"[PROGRESS]: one line per goal done ({done})")
    summ = [os.path.join(dp, f) for dp, _, fs in os.walk(r['root']) for f in fs if f == 'mission_summary.json']
    if summ:
        import json
        pr = json.load(open(summ[0])).get('mission_stats', {}).get('progress', {})
        check(len(pr.get('coverage', [])) == len(seen), "the coverage in the progress of the summary")


def seen_range():
    print("== what counts as seen (config.SEEN_RANGE_M) ==")
    gm = global_maps.GlobalGrid(0.03)
    xs, ys = np.meshgrid(np.arange(-1.92, 1.92, 0.03) + 0.015, np.arange(-1.92, 1.92, 0.03) + 0.015)
    pts = np.c_[xs.ravel() + 5.0, ys.ravel() + 2.0, np.zeros(xs.size)]
    mask = np.ones(len(pts))
    gm.update(pts, mask)
    gm.mark_seen(pts, mask, (5.0, 2.0), 1.5)
    q = np.array([[5.2, 2.0], [6.4, 2.0], [6.6, 2.0], [6.8, 3.8], [9.0, 9.0]])
    check(list(gm.seen_many(q[:, 0], q[:, 1], None)) == list(gm.known_many(q[:, 0], q[:, 1])),
          "range None: seen = known (the whole window)")
    check(list(gm.seen_many(q[:, 0], q[:, 1], 1.5)) == [True, True, False, False, False],
          "range 1.5 m: only the cells observed within 1.5 m of the robot")
    check(gm.is_seen(6.4, 2.0, 1.5) and not gm.is_seen(6.6, 2.0, 1.5), "is_seen as seen_many")


def main():
    unit()
    seen_range()
    mission()
    print(f"\n{'ALL OK' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
