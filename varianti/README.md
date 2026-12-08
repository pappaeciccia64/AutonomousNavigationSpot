# varianti

Alternatives and one-off tools kept out of the main code (see the main repository's
CHANGELOG, 2026-11-20), to compare them with it. Since 05-12 a plain folder of the main
repository (d10f767); its own git history until then (with old mission maps, 5.4 GB) was
deleted from disk on 08-12.

- `tools/`: analyses and comparisons already used for a decision, and tools that compare
  switches no longer in the main code. Run them from the main repository folder, e.g.
  `python3 varianti/tools/slope_check.py`. The links here (spot_explorer, tests, MissionLogs,
  MissionMap, graph) let them find the code and the data as they did in tools/.
- `tools/slope_baseline.py`: the old edge slope (height differences over a 0.48 m base), out of
  the main code on 05-12; slope_check.py and plane_thresholds.py compare it with the plane.
- Tools that compared switches since removed (bench_edges, bench_refresh) only work on the code
  of the tag `switches-before-cleanup-2026-11-20`: `tools/run_at_tag.sh` runs them there, in a
  temporary worktree with this checkout's mission data, e.g.
  `varianti/tools/run_at_tag.sh switches-before-cleanup-2026-11-20 tools/bench_edges.py --max-scans 150`.
- The cells left the main code on 03-12; what only served them (side_rules, cell_on_the_way,
  route_line, compare_cell_rules, compare_route_line, run_legacy_mission) was removed on 06-12
  (user: not wanted any more); they are still in commit d10f767.

## Launch and check

    python3 varianti/run.py --list
    python3 varianti/run.py --with a_star,ground_from_grid -- <arguments of run_mission.py>
    flock ~/spotSDK/test_results/.lock python3 varianti/check.py     # all variants: hooks + tests

Each variant replaces one or more functions ("hooks") of the main code at start-up; check.py says
when the main code no longer has them. Variant tests are in variant_tests/ (tests/ is a link to
the main repository's tests).

event_driven_planning (08-12): the stop for no new plan stays at 3 x 0.4 s with the variant on.
Until 05-12 it followed the variant's period (3 x 0.03 s, shorter than one cycle) and the cruise
stopped almost at every cycle: test_cruise failed (24-11: the 0.8 m box scenario; 08-12: 21
cruises instead of 1 for three goals). With 1.2 s test_cruise passes.

## The stop-and-go (removed from the main code on 25-11)

`tools/run_stop_and_go_mission.sh [run_mission args]`: the mission with the stop-and-go, on the code of 6dc6cbe (the last commit before its removal) in a temporary worktree; `--test` runs that code's tests/test_mission.py.
