#!/usr/bin/env python3
"""
Snapshot of what the code DECIDES, to check that a cleanup does not change the behaviour.

    python3 tools/behaviour_snapshot.py record before.json        # before touching the code
    ... a cleanup step ...
    python3 tools/behaviour_snapshot.py check before.json         # after: same behaviour?
    python3 tools/behaviour_snapshot.py compare before.json after.json

Two parts, both deterministic (same code -> same snapshot, checked by running it twice):

  perception  real scans saved by missions (MissionMap/<mission>/scans), packed back into
              Spot's messages (tools/saved_scan.py) and run through the real fetch_scan +
              process_scan, in mission order (the low-obstacle filter has memory). Per scan,
              a fingerprint of every output layer: obstacle distance after the filters,
              corrected terrain, valid cells, never-written cells, slope, roughness,
              obstacle mask.
  replay      the same missions through tests/test_replay.py (global maps, graph updates,
              Dijkstra at every attempt start): the fingerprint of all edges and weights after
              every graph update, every path found, and the replay summary.

Whole missions are NOT in the snapshot: the cruise runs in real time with two threads, two
runs of the same code already differ. Check them with tests/test_cruise.py,
tests/test_any_goal.py and tools/sim_missions.sh (also with the variants: VARIANTS=...).
The parts 'missions' and 'cruise' (fake stop-and-go missions on cells, cruise on cells) were
removed on 08-12 with the cells and the stop-and-go.

check / compare print what differs (first scans, first edges, first log lines) and exit 1
if anything does. A difference is not necessarily a bug: if the step was meant to change
behaviour, say so in its commit and record a new snapshot.

The missions it reads are among those tracked in the repository (README, "Missions in the
repository"); --data is the folder that holds MissionMap/, MissionLogs/ (default: the
repository of this script).
"""
import argparse
import contextlib
import datetime
import hashlib
import io
import json
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path[:0] = [REPO, HERE, os.path.join(REPO, 'tests')]

MISSIONS = ['13-10-2026_12-14-30', '13-10-2026_12-40-38', '26-10-2026_15-11-21', '28-10-2026_13-50-46']
PARTS = ('perception', 'replay')
MARK = '@@SNAPSHOT@@'
WORKER_TIMEOUT_S = 900     # one scan set or replay: a hung one must not block the queue


def _h(*arrays, decimals=6):
    """Short fingerprint of arrays (rounded: the last float bits are not behaviour)."""
    import numpy as np
    m = hashlib.sha1()
    for a in arrays:
        a = np.asarray(a)
        if a.dtype.kind == 'f':
            a = np.round(a.astype(np.float64), decimals)
            a[a == 0] = 0.0                          # -0.0 and 0.0 alike
        m.update(str(a.shape).encode())
        m.update(np.ascontiguousarray(a).tobytes())
    return m.hexdigest()[:12]


# --------------------------------------------------------------------------------------
# Workers (each in its own process: the mission code keeps state in module globals)
# --------------------------------------------------------------------------------------
def work_perception(mission, data):
    import glob
    import numpy as np
    from saved_scan import decode_and_process, load
    files = glob.glob(os.path.join(data, 'MissionMap', f'Mission_{mission}', 'scans', '*.npz'))
    if not files:
        return None                   # mission data not in this --data folder: skipped, not "0 scans"
    files.sort(key=lambda f: float(np.load(f)['time']))
    out = []
    for f in files:
        _lg, s = decode_and_process(load(f))
        layers = dict(od=s.od, terrain=s.terrain, is_valid=s.is_valid, unwritten=s.unwritten,
                      grad=s.grad, rough=s.rough, mask=s.obstacle_mask)
        out.append(dict(scan=os.path.basename(f),
                        layers={k: _h(v) for k, v in layers.items()},
                        obstacle_cells=int(np.sum(np.asarray(s.obstacle_mask) < 0)),
                        valid_cells=int(np.sum(np.asarray(s.is_valid, bool)))))
    return out


def work_replay(mission, data):
    import numpy as np
    import test_replay as R
    from spot_explorer.mission import mission_prm
    from spot_explorer.planning import roadmap
    R.ROOT = data
    graphs, paths = [], []
    rebuild = mission_prm.rebuild_prm_edges

    def recorded_rebuild(prm, gm, *a, **kw):
        r = rebuild(prm, gm, *a, **kw)
        if kw.get('incremental', True):              # not the full-build twin of the replay check
            keys = sorted((min(u, v), max(u, v), w) for u, lst in prm.edges.items() for v, w in lst)
            graphs.append(dict(edges=len(keys), h=_h(np.array([k[:2] for k in keys], dtype=np.int64),
                                                     np.array([k[2] for k in keys], dtype=np.float64))))
        return r
    mission_prm.rebuild_prm_edges = recorded_rebuild
    dijkstra = roadmap.PRM.find_path_dijkstra

    def recorded_dijkstra(self, start, goal, *a, **kw):
        p = dijkstra(self, start, goal, *a, **kw)
        paths.append([int(start), int(goal), None if p is None else [int(n) for n in p]])
        return p
    roadmap.PRM.find_path_dijkstra = recorded_dijkstra
    _name, out = R.replay_mission((mission, True, None))
    if out is None:
        return None
    for k in ('seconds', 'graph_time_s'):
        out.pop(k, None)
    return dict(summary=json.loads(json.dumps(out, default=str)), graphs=graphs, paths=paths)


WORKERS = dict(perception=work_perception, replay=work_replay)


def worker_main(part, item, data):
    real = sys.stdout
    with contextlib.redirect_stdout(io.StringIO()):
        res = WORKERS[part](item, data)
    real.write(MARK + json.dumps(res) + '\n')


# --------------------------------------------------------------------------------------
# Record / compare
# --------------------------------------------------------------------------------------
def _run_worker(part, item, data):
    try:
        p = subprocess.run([sys.executable, os.path.abspath(__file__), '_worker', part, item, '--data', data],
                           capture_output=True, text=True, cwd=REPO, timeout=WORKER_TIMEOUT_S)
    except subprocess.TimeoutExpired as e:
        tail = (e.stdout or b'')[-1500:]
        tail = tail.decode(errors='replace') if isinstance(tail, bytes) else tail
        return None, f"did not end within {WORKER_TIMEOUT_S} s (a mission that never ends?); last output:\n{tail}"

    for line in p.stdout.splitlines():
        if line.startswith(MARK):
            return json.loads(line[len(MARK):]), None
    return None, (p.stderr or p.stdout)[-2000:]


def _git_state():
    try:
        head = subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], cwd=REPO, capture_output=True, text=True).stdout.strip()
        dirty = subprocess.run(['git', 'status', '--porcelain', '--', 'spot_explorer'], cwd=REPO,
                               capture_output=True, text=True).stdout.strip()
        return head + (' + uncommitted changes in spot_explorer/' if dirty else '')
    except OSError:
        return '?'


def record(path, parts, missions, data, jobs):
    jobs_list = [(p, m) for p in parts for m in missions]
    snap = dict(meta=dict(date=datetime.datetime.now().isoformat(timespec='seconds'), code=_git_state(),
                          repo=REPO, data=data, parts=list(parts)),
                **{p: {} for p in parts})
    print(f"Recording {len(jobs_list)} jobs ({', '.join(parts)}) with {jobs} processes...")
    with ThreadPoolExecutor(jobs) as ex:
        futs = {ex.submit(_run_worker, p, m, data): (p, m) for p, m in jobs_list}
        for fut, (p, m) in futs.items():
            res, err = fut.result()
            if res is None:
                if err:
                    print(f"  [ERROR] {p} {m}:\n{err}")
                else:
                    print(f"  [SKIP] {p} {m}: no data on this PC")
                snap[p][m] = None
                continue
            snap[p][m] = res
            n, what = (len(res), 'scans') if p == 'perception' else (len(res['graphs']), 'graph updates')
            print(f"  {p:10s} {m:22s} {n:5d} {what}")
    with open(path, 'w') as fh:
        json.dump(snap, fh)
    print(f"Snapshot: {path} (code {snap['meta']['code']})")
    return snap


def _first(items, n=5):
    return items[:n] + ([f"... and {len(items) - n} more"] if len(items) > n else [])


def compare(a, b):
    """Differences between two snapshots, as lines; [] = same behaviour."""
    out = []
    for part in PARTS:
        if part not in a or part not in b:
            continue
        for key in sorted(set(a[part]) | set(b[part])):
            x, y = a[part].get(key), b[part].get(key)
            if x is None or y is None:
                if (x is None) != (y is None):
                    out.append(f"{part} {key}: only in the {'old' if y is None else 'new'} snapshot "
                               f"(mission data missing where the other one ran? see --data)")
                continue
            if part == 'perception':
                if len(x) != len(y):
                    out.append(f"perception {key}: {len(x)} scans in the old snapshot, {len(y)} in the new")
                    continue
                diffs = [f"{s['scan']}: {', '.join(k for k in s['layers'] if s['layers'][k] != t['layers'][k])} "
                         f"(obstacle cells {s['obstacle_cells']} -> {t['obstacle_cells']}, "
                         f"valid {s['valid_cells']} -> {t['valid_cells']})"
                         for s, t in zip(x, y) if s['layers'] != t['layers']]
                if diffs:
                    out.append(f"perception {key}: {len(diffs)} of {len(x)} scans differ")
                    out += ['    ' + d for d in _first(diffs)]
            else:
                g = [i for i, (s, t) in enumerate(zip(x['graphs'], y['graphs'])) if s != t]
                if g or len(x['graphs']) != len(y['graphs']):
                    i = g[0] if g else min(len(x['graphs']), len(y['graphs']))
                    out.append(f"replay {key}: graph differs from update {i + 1} of {len(x['graphs'])} "
                               f"({len(g)} updates differ; edges {x['graphs'][i]['edges'] if i < len(x['graphs']) else '-'} -> "
                               f"{y['graphs'][i]['edges'] if i < len(y['graphs']) else '-'})")
                p = [i for i, (s, t) in enumerate(zip(x['paths'], y['paths'])) if s != t]
                if p or len(x['paths']) != len(y['paths']):
                    out.append(f"replay {key}: {len(p)} of {len(x['paths'])} paths differ"
                               + (f", first: {x['paths'][p[0]]} -> {y['paths'][p[0]]}" if p else ''))
                if x['summary'] != y['summary']:
                    ks = [k for k in set(x['summary']) | set(y['summary']) if x['summary'].get(k) != y['summary'].get(k)]
                    out.append(f"replay {key}: summary differs in {', '.join(sorted(ks))}")
    return out


def main():
    if len(sys.argv) > 1 and sys.argv[1] == '_worker':
        ap = argparse.ArgumentParser()
        ap.add_argument('cmd'); ap.add_argument('part'); ap.add_argument('item'); ap.add_argument('--data')
        a = ap.parse_args()
        worker_main(a.part, a.item, a.data)
        return 0
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__.split('\n\n', 2)[2])
    ap.add_argument('cmd', choices=['record', 'check', 'compare'])
    ap.add_argument('files', nargs='+', help='record: output; check: the snapshot to check against; compare: two snapshots')
    ap.add_argument('--parts', nargs='+', choices=PARTS, default=None, help='default: both')
    ap.add_argument('--missions', nargs='+', default=MISSIONS, help='saved missions for perception and replay')
    ap.add_argument('--data', default=REPO, help='folder with MissionMap/, MissionLogs/, graph/')
    ap.add_argument('-j', '--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    a = ap.parse_args()
    data = os.path.abspath(a.data)
    if a.cmd in ('record', 'check') and not os.path.isdir(os.path.join(data, 'MissionMap')):
        sys.exit(f"No MissionMap/ in {data}: give the folder of the mission data with --data")
    if a.cmd == 'record':
        record(a.files[0], a.parts or list(PARTS), a.missions, data, a.jobs)
        return 0
    if a.cmd == 'compare':
        old, new = (json.load(open(f)) for f in a.files[:2])
    else:
        old = json.load(open(a.files[0]))
        # Only today's parts: an old snapshot may also hold 'missions' or 'cruise' (removed 08-12).
        parts = [p for p in old['meta']['parts'] if p in PARTS and (a.parts is None or p in a.parts)]
        missions = sorted({m for p in PARTS if p in old for m in old[p]}) or a.missions
        # A file of its own: several sessions may run a check at the same time.
        fd, tmp = tempfile.mkstemp(prefix='behaviour_snapshot_now_', suffix='.json')
        os.close(fd)
        new = record(tmp, parts, missions, data, a.jobs)
    print(f"\nBefore: {old['meta']['date']}, code {old['meta']['code']}")
    print(f"After:  {new['meta']['date']}, code {new['meta']['code']}\n")
    diffs = compare(old, new)
    if not diffs:
        print("SAME BEHAVIOUR: no difference in any part.")
        return 0
    print("DIFFERENCES:")
    print('\n'.join(diffs))
    return 1


if __name__ == '__main__':
    sys.exit(main())
