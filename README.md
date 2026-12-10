# Autonomous exploration with Spot

Spot explores on its own a rectangular area: it walks from goal to goal (the points of a serpentine over the area, or the frontier of what it has seen), builds a map of obstacles and terrain while it walks, chooses its paths on a graph of nodes and travels them only as far as the live scan confirms they are free. At the end of the mission it goes back to the starting point with GraphNav and saves everything needed to understand, afterwards, what it did and why.

The history of the changes, with the measurements of the missions that motivated them, is in [`CHANGELOG.md`](CHANGELOG.md). What to check in the next field test is in [`FIELD_TEST.md`](FIELD_TEST.md); ideas, postponed decisions and work to do, with the data needed to decide them, in [`TODO.md`](TODO.md).

---

## Running a mission

**Requirements** (the ones it runs with today): Python 3.8, the Spot SDK (`bosdyn-client`, `bosdyn-core`, `bosdyn-api` 5.1.x), `numpy`, `scipy`; `matplotlib` only for the viewers. For the SDK see also `docker-requirements.txt`.

1. Copy **the whole folder** to the computer connected to the robot (not a single file: the modules must be the same version).
2. Check that the modules are consistent:
   ```bash
   python3 tools/preflight.py      # must say "All files are consistent with each other."
   ```
3. Put the robot at the starting point, facing the area to explore (optional: any fiducial 1–2 m away, in front or behind; Spot recognizes the Boston Dynamics AprilTag 36h11, not ArUco. See `START_FIDUCIAL_ID` in `spot_explorer/config.py`).
4. Start:
   ```bash
   python3 run_mission.py
   ```
   The robot address is in `main()` of `spot_explorer/mission/run.py` (`192.168.80.3`). The credentials are handled by the SDK (`bosdyn.client.util.authenticate`): with the original SDK they are given with the variables `BOSDYN_CLIENT_USERNAME` and `BOSDYN_CLIENT_PASSWORD`, otherwise it asks for them in the terminal. Careful: on the development computer that SDK file was modified to use fixed credentials; on a new computer, with a freshly installed SDK, the variables are needed.

**Parameters.** All the numbers that are changed in the field are in `spot_explorer/config.py`; those specific to a module (terrain thresholds in `perception/`, graph in `planning/roadmap.py` and `planning/edge_evaluation.py`, frontier in `planning/safe_frontier.py`, speeds in `robot/motion.py`) stay there.

**Mission size.** The default is in `config.py` (`MISSION_LENGTH_M`, `MISSION_WIDTH_M`): today 14 m ahead of the robot × 16 m to its left. For a single mission, without touching the code:
```bash
python3 run_mission.py --length 14 --width 10          # metres: ahead of the robot, to its left
```
The `[CONFIG] Mission area` line of the log says which value was used and where it came from.

**Where the robot starts in the area.** `config.MISSION_START_POSITION`, or for a single mission `--start`. The area has its **points** every 2 m (`mission/area.py`), the first and the last 1 m inside the border: they are the goals of the serpentine and fixed nodes of the graph, and the robot stands on one of them, so it is 1 m inside the borders near it. Looking at the area from above with the robot's forward direction up:

| | left | centre | right |
|---|---|---|---|
| **top** (area behind) | `top-left` | `top-centre` | `top-right` |
| **centre** | `centre-left` | `centre` | `centre-right` |
| **bottom** (area ahead) | `bottom-left` | `bottom-centre` | `bottom-right` (default) |

```bash
python3 run_mission.py --start centre              # the robot in the middle of the area
python3 run_mission.py --start bottom-left         # area ahead and to the RIGHT of the robot
```
The `[CONFIG] Mission area` line gives how far the area goes behind, ahead, right and left of the robot. An unknown start name: the mission does not start.

In a simulator (Isaac Sim, or a kinematic one without physics): `run_mission.py --sim`, see `sim/README_SIM.md` and `SIMULATOR.md`.

Where the goals come from (`--goals`, `config.MISSION_GOALS`): `serpentine` (default) takes the points of the area in the order of a serpentine (strips parallel to the robot's heading, from the side nearest to the robot), skipping a point whose surroundings (1 m) are already 90% seen (`spot_explorer/mission/serpentine.py`); `frontier` takes the frontier node that is cheapest to reach from the robot for Dijkstra, no line to follow (`spot_explorer/mission/frontier.py`); `--frontier-side seen` (default: a node seen free next to the unseen) or `unseen` (a node never seen next to one seen free: the first node beyond what is seen). The serpentine is also the route of the visit of its paths (they keep near the strips); the frontier has none. The goal further into the unseen is the variant `varianti/frontier_beyond.py`. Both end at 97% of the area seen, or when no goal is left that the robot can reach. The navigation is the same in both; the option is there to compare them, in the simulator first.

**Mission graph.** Random nodes plus the points of the area as fixed nodes (`planning/mission_graph.py`, `planning/graph_nodes.py`):
```bash
python3 run_mission.py --distribution poisson --density 9 --seed 7     # default: poisson, 9 nodes/m², random seed
```
| Argument | Default | What it does |
|---|---|---|
| `--min-edge`, `--max-edge` | 0.5, 1.25 m | Minimum and maximum edge length |
| `--distribution` | `poisson` | `uniform` (classic PRM, with holes and clumps), `poisson` (minimum distance between nodes), `jittered` (one random point in every small square), `halton` (quasi-random, very uniform) |
| `--density` | 9 nodes/m² | How many random nodes per m² |
| `--seed` | random | Same seed, same graph. If missing one is drawn; the one used is in the log (`[GRAPH] Random nodes`, with the command to repeat it) and in `mission_summary.json` |

The graph is relative to the robot pose at power-on. With sides multiple of 2 m it is the same, node for node, as the one of the missions before 03-12-2026 (when the points were the centres of 2 m cells) with the same seed. Until then there was also a regular lattice of nodes (`--graph lattice`): it is in git, commit `af95d6d`. The coverage (how far a point of the area can be from the nearest node) is measured and written in the log. To look at the graphs before going out: `python3 tools/bench_graph.py`. It uses the same parameters as the mission (`config.py`) and opens an image with the four distributions side by side and a table; at the end it prints, for each graph, the lines to put in `config.py` (or the arguments of `run_mission.py`) to use exactly that one in a mission, seed included. To try other values without touching `config.py`, change the TEST block at the top of the file. From the command line, with the same defaults as the mission:
```bash
python3 tools/bench_graph.py --compare-methods methods.png --seed 7 --zoom -2 2 -2 2       # the four distributions side by side, with the numbers
python3 tools/bench_graph.py --distribution halton --seed 7 --preview halton.png --zoom -2 2 -2 2   # just one
python3 tools/bench_graph.py --compare-density --seed 7                                   # nodes, edges, coverage as the density varies
```

---

## How a mission works

### Area and exploration
The area is a rectangle (`mission/area.py`) fixed on the robot pose at power-on: its **length** goes forward, its **width** to the left. The goals come from the serpentine or the frontier (see *Running a mission*); the loop is `FrontierMission` (`mission/frontier.py`), with what every mission shares in `mission/exploration.py`. How a goal is reached (`mission/travel.py`): a way longer than `travel.GRAPHNAV_MIN_WAY_M` (8 m on flat ground, provisional) goes with GraphNav to the waypoint nearest to the goal (it localizes there and corrects the odometry drift), then in cruise, unless that waypoint would not bring the robot nearer to the goal. A goal is done when the robot gets within `GOAL_REACHED_TOLERANCE_M` (0.65 m) of it, or while walking (the next goal prepared by the planning thread, no stop); it is left as soon as its surroundings are seen while walking. A goal done with the robot within `GOAL_WAYPOINT_RADIUS_M` (1.35 m) gets a GraphNav waypoint. A goal without a path is refused for the mission and the next one chosen.

### An attempt (`GoalAttempt` in `mission/goal_attempt.py`)
The attempt is a cruise (`mission/attempt_cruise.py`): its start (scan, maps, graph, goal and path, `attempt_scan.py`) is the first cycle of the planning thread, then the robot walks along the path without stopping while the planning thread re-plans (`mission/planning_cycle.py`). The start and the outcome are in `goal_attempt.py`. One attempt can do several goals in a row without stopping.
1. **Scan** of Spot's local grid (obstacle_distance, terrain, terrain_valid): corrected terrain, never-written cells discarded, slope and roughness, obstacle mask (`perception/spot_grid.py`).
2. **Global maps** accumulated over the whole mission: occupancy (an obstacle counts only after several observations), terrain, free space (`perception/global_maps.py`).
3. **Graph** (`planning/mission_graph.py`, `planning/graph_nodes.py`, `planning/roadmap.py`, `planning/edge_evaluation.py`): the nodes are random nodes with the points of the area included (see *Mission graph*); the edges go from 0.5 to 1.25 m. Every edge is vetoed or weighted with occupancy, longitudinal and lateral slope (also measured beyond the nodes, by half a body on each side) and a preliminary discard on the live scan. At the attempt start only the edges near the new data are re-evaluated.
4. **Path** to the goal with Dijkstra over the whole graph: it goes wherever a path exists, however long the way round.
5. **Cruise** with the **safe frontier** (`planning/safe_frontier.py`, `mission/planning_cycle.py`): every 0.4 s the planning thread takes a fresh scan, updates maps and edges, runs Dijkstra and the frontier, and the stretch confirmed free of each plan is sent to Spot as one path command (`motion.PathCommand`) that replaces the previous one without stopping. No way on is a block at once: the goal is left for this attempt (refused for the mission only when the graph has no path to it) and the next one chosen while walking; blocked on the spot several times without moving, the attempt ends and counts as a failed goal.
   - The robot walks forward or backward along the path, never sideways; the rotation at the start of a path is made on the spot inside the same command.
   - While walking it drops GraphNav "breadcrumbs" (waypoints) along the way: the GraphNav trips to distant goals and the return to `wp_0` use them.
6. **Gait** from the terrain of the confirmed stretch (`robot/motion.select_mobility_params`, `perception/gait.py`): PLAIN, MODERATE (crawl), HARD (crawl), with maximum speeds per level; in cruise a lighter level only after the plans have asked for it for a while.

### Safety
- Speed limits on every command, stop halfway through a move, time limit for every move and every GraphNav trip.
- Fall detection: the robot gets up, the spot is marked as dangerous in the map; at the third fall the mission stops.
- **Battery** (`robot/battery.py`): charge read at every turn and saved in `battery.csv` with the consumption per minute and per metre. Below `BATTERY_RETURN_PCT` (today 30%, provisional) the mission stops exploring and closes as at the end of a mission, with the return to `wp_0`; what is not explored stays unexplored.
- GraphNav re-anchors the localization on the nearest waypoint if it gets lost; it never declares "arrived" without being there.
- If the mission is interrupted (exception or Ctrl+C) with the robot powered, the robot is stopped, sat down and powered off, and the GraphNav map is downloaded.

### End of the mission
It gets here when the frontier is empty, or earlier if the battery drops below the return threshold. Final scan, summary (`[MISSION STATS]`, `[TIMING]`), Spot loop closure on the whole GraphNav graph (at most 45 s) and anchoring, return to `wp_0` with GraphNav (with shortcuts chosen on the way), sit, power off, download of the GraphNav graph. If the starting fiducial says the robot stopped more than 0.30 m from the start, GraphNav is relocalized on the tag and the robot goes back to `wp_0` again (at most twice). During exploration Spot's loop closure is off: the trips use our shortcuts (edges seen free in the global map). At every GraphNav arrival the odometry drift is measured (`drift.csv`).

---

## Code layout

| Path | What it does |
|---|---|
| `run_mission.py` | Starts a mission (`spot_explorer.mission.run.main`) |
| `spot_explorer/config.py` | All the mission parameters, read as `P.NAME` |
| `spot_explorer/records.py` | Statistics, logs and saved data (CSV, scan bundles, views); nothing here decides the movement |
| `spot_explorer/planar.py` | Plane geometry used everywhere (angles, distance from a segment or a broken line, length): one function per question |
| `spot_explorer/legacy.py` | Old Italian names of tags, values and keys, so the tools still read missions recorded before 30-10-2026 |
| `spot_explorer/mission/` | `run.py` start-up, closure and command line; `area.py` the mission area and its points; `exploration.py` what every mission shares (`Mission`: the attempt, GraphNav trips, coverage, progress); `frontier.py` the goal loop and the frontier goals; `serpentine.py` the serpentine goals; `travel.py` cruise or GraphNav to a goal; `goal_attempt.py` one attempt (`GoalAttempt`), with its start in `attempt_scan.py`, the cruise in `attempt_cruise.py` and `planning_cycle.py`, outcomes in `attempt_common.py`; `mission_prm.py` the graph during the mission (build, edge update); `recovery.py` the retreat after a fall; `summary.py` options line and end-of-mission summary |
| `spot_explorer/planning/` | `mission_graph.py` the mission graph and its edge update; `graph_nodes.py` random nodes; `roadmap.py` the PRM (graph, penalties, Dijkstra); `edge_evaluation.py` edge vetoes and weights; `edge_stats.py` veto statistics; `safe_frontier.py` the safe frontier and its thread |
| `spot_explorer/perception/` | `spot_grid.py` the local grid and its processing; `global_maps.py` global maps; `slopes.py` edge slope; `geometry.py` robot footprint and clearances; `gait.py` gait thresholds; `low_obstacles.py` the filter of low intermittent obstacles (grass) on their history |
| `spot_explorer/graphnav/` | `map_recording.py` recording, waypoints, breadcrumbs, loop closure, download; `navigation.py` GraphNav moves and return to `wp_0`; `localization.py` localization, re-anchoring, drift; `map_shortcuts.py` shortcuts; `apriltags.py` starting fiducial and correction of the return |
| `spot_explorer/robot/` | `connection.py` robot connection and E-Stop; `motion.py` motion commands (`PathCommand`), gait, falls; `battery.py` charge and early return; `photos.py` camera photos at blocks; `errors.py` the error rules (which SDK errors are caught) |
| `spot_explorer/sim/` | the simulated Spot of `run_mission.py --sim`: robot and SDK clients, world, controller, GraphNav, lidar, link to Isaac Sim (see `sim/README_SIM.md`) |
| `tools/` | `mission_report.py`, `mission_viewer.py`, `live_viewer.py` (no SDK needed); `preflight.py`, `compare_logs.py`, `profile_cycle.py`; `bench_graph.py` (also the graph command line), `bench_loop_closure.py`, `bench_fiducial.py`, `bench_cruise.py` (planning cycle speed, e.g. on the CORE I/O) bench tests; `grid_rate_check.py` (how often Spot renews its grids), `calibration.py` (cost weights and gait thresholds from the logs), `gait_trial.py` (gait trials on a track, on the robot), `capture_scene.py` (standing capture for the grass); `core_*.sh`, `core_check.py`, `estop_laptop.py` (missions from the CORE I/O); `behaviour_snapshot.py` (what the code decides on saved scans and replays: same behaviour before and after a cleanup step), `saved_scan.py` (a saved scan back into Spot's messages), `replay_cruise_ends.py` (the cruise ends of real missions planned again with today's code); `sim_viewer.py`, `sim_sensor_viewer.py`, `sim_selftest.py`, `sim_turn_check.py` (the simulator), `sim_missions.sh` (quick check of a change: real missions on the kinematic simulator, serpentine and frontier; `VARIANTS=...` with variants of `varianti/` on; the mission data go to its output folder, not into the repository: `SPOT_DATA_ROOT`) |
| `tests/` | `fake_world.py` (the fake robot, world and GraphNav of the long tests), `test_e2e_loop.py`, `test_mission.py`, `test_replay.py` (+ `replay_reference.json`), `test_path_command.py` (+ `fake_spot.py`), `test_cruise.py`, `test_cruise_rules.py`, `test_frontier.py`, `test_serpentine.py`, `test_travel.py`, `test_any_goal.py`, `test_coverage.py`, `test_errors.py`, `test_sim_core.py` |

---

## Mission options

The options that change how a mission runs. The log reports them in the `[CONFIG] SWITCHES`
line and `mission_summary.json` in the `switches` entry. Alternatives still being tried are not
in this code: they are variants in the `varianti/` folder (branch `varianti` of this repository),
which replace functions of this code at start-up (`python3 varianti/run.py --with <variant> --
<arguments of run_mission.py>`).

| Option | Default | What it does |
|---|---|---|
| `config.MISSION_GOALS` | `serpentine` | Where the goals come from: `serpentine` or `frontier` (`--goals`, see *Running a mission*) |
| `geometry.ROBOT_CLEARANCE_AIR_M` | `0.05` | Air between body and obstacles: the path line stays 0.25 m + this value (0.30 m) from the obstacles, one threshold for frontier, edges, nodes and goals |
| `config.GRAPHNAV_ARRIVAL_HEADING` | `toward_goal` | Heading on arrival of the GraphNav trips to distant goals and of the returns: facing the goal to attempt; `waypoint` = the waypoint's, `free` = no final rotation. The return to wp_0 always keeps the starting heading |
| `config.WP0_FIDUCIAL_CORRECTION` | `True` | At the end of the mission, if the starting tag says the robot is more than `WP0_FIDUCIAL_TOLERANCE_M` (0.30 m) from the start, relocalization on the tag and a new return to wp_0 (at most twice) |
| `config.GRAPHNAV_RETURN_NEAR_M` | `1.0` | Return to wp_0 stopped within this distance: it stays unsuccessful, but fiducial and drift are measured anyway |
| `config.GRAPHNAV_SHORTCUTS` | `True` | Shortcuts in the GraphNav graph before every move |
| `config.GRAPHNAV_SDK_LOOP_BUDGET_FINAL_S` | `45.0` | Full loop closure at the end of the mission, before anchoring (0 = off) |
| `config.BATTERY_RETURN_PCT` | `30.0` | Below this charge (2 readings in a row) the mission closes and goes back to `wp_0` (0 = return off, the charge is measured anyway) |

---

## What is saved

Every mission has a name `Mission_<day-month-year>_<time>` and three folders:

| Folder | Content | Typical size |
|---|---|---|
| `MissionLogs/<mission>/` | `mission_log.txt` (all the output, with the time on every line), `segments.csv` (one leg per row: slope, gait, real tilt; missions up to 25-11, the stop-and-go legs), `trajectory.csv` (position 5 times per second during the moves), `frontier_live.csv`, `drift.csv`, `battery.csv` (charge and consumption), `mission_summary.json` | 0.5 MB |
| `MissionMap/<mission>/` | `scans/` (one bundle per scan: raw and derived layers, frontier, decision), `*_vis.npz` (graph views), `*_BLOCKED_*.npz`, global maps `.pkl` | 70 MB |
| `graph/<mission>/` | downloaded GraphNav graph (`Graph_<date>`, `Grafo_<date>` in missions before 30-10-2026), with the waypoint snapshots | 150 MB |

---

## Missions in the repository

New missions are written to `MissionLogs/`, `MissionMap/` and `graph/` and are **not** tracked
(`.gitignore`). A selection of real-robot missions is tracked, for the tests and the comparisons:
their logs (`MissionLogs/<mission>/`) and their scans (`MissionMap/<mission>/scans/`), no photos,
no GraphNav map (`graph/`), no views or global maps (they are rebuilt from the scans). Chosen on
05-12-2026 to cover different cases; to add one: `git add -f MissionLogs/<mission> MissionMap/<mission>/scans`
and a row here.

| Mission | Where, how | Why it is here |
|---|---|---|
| 08-10 16:29 | indoors, stop-and-go | the trials of 08-10: 12 blocks, narrow passages |
| 12-10 14:47 | indoors, stop-and-go | 12 blocks, the longest of 12-10 |
| 12-10 17:16 | outdoors, slopes | first day outside: HARD gait |
| 12-10 17:32 | outdoors, slopes | replay test; slope log |
| 13-10 11:22 | indoors, stop-and-go | 19 blocks among close obstacles; replay test |
| 13-10 12:14 | outdoors, slope | perception check (`behaviour_snapshot`); replay test |
| 13-10 12:40 | outdoors, slope | perception check; replay test |
| 22-10 16:04 | outdoors, the longest stop-and-go | 23 GraphNav trips, 57 blocks |
| 26-10 15:11 | outdoors, hill, long | perception check; 8 GraphNav trips |
| 28-10 13:50 | grass | perception check; GraphNav STUCK |
| 28-10 14:17 | tall grass at the start | blocked almost at once: a limit case |
| 28-10 14:23 | tall grass | drift measured with the tag at the end (1.09 m in 26 min) |
| 29-10 10:57 | grass uphill | the largest drift (2.8 m in 15 min) |
| 29-10 15:31 | from the laptop | an emergency shutdown |
| 03-11 16:02 | indoors, cruise | the first days of the cruise in the room |
| 04-11 14:08 | outdoors, cruise, 19 min | the only long cruise outside: slopes, 66 HARD gait changes |
| 04-11 16:52 | cruise on the CORE I/O | slow hand-offs (4.1-4.7 s); GraphNav ROUTE_BLOCKED |
| 09-11 13:01 | CORE I/O, no laptop | the first mission with the E-Stop on the CORE |
| 09-11 14:36 | CORE I/O | where the cruise broke (the place of the ping-pong) |
| 09-11 14:53 | CORE I/O | the 2-minute ping-pong: goal within tolerance, path back and forth |
| 09-11 15:32 | CORE I/O | an emergency shutdown |

Isaac Sim missions (same files), on the code after the cleanup of 05-12 to 09-12; not the
kinematic ones (they are made again in minutes with `tools/sim_missions.sh`). Ramps:
`--length 10 --width 4 --goals serpentine --density 5`, Isaac's grids carry no `gpe` (always 0).
Boscaglia: `--length 14 --width 14 --seed 177747119 --density 5`.

| Mission | World, goals | Why it is here |
|---|---|---|
| 10-12 11:51 | ramp_8deg (15%), serpentine | slope estimate at most 0.141, never HARD |
| 10-12 12:01 | ramp_11deg (20%), serpentine | estimate 0.199-0.200, right on the HARD threshold: MODERATE and HARD in turn (53 s, 67 s) |
| 10-12 12:10 | ramp_14deg (25%), serpentine | estimate 0.229 for a true 0.25, HARD; Isaac's policy stops at x ~2.3 m (its limit), 5 goals ended "no progress for 60 s" |
| 10-12 12:25 | boscaglia, frontier, `--frontier-side seen` | as 14:25, with one GraphNav trip to a far goal |
| 10-12 14:25 | boscaglia, frontier, `--frontier-side seen` | 100% seen in 6.5 min (75% at 3.9 min), 76 goals |
| 10-12 14:35 | boscaglia, frontier, `--frontier-side unseen` | 100% seen in 6.5 min (75% at 3.9 min) with 32 goals |
| 10-12 14:45 | boscaglia, serpentine | 99% in 6.9 min, 39 goals, 7 refused: the reference of 03-12 17:14 after the cleanup |
| 10-12 12:36 | boscaglia, frontier unseen | stopped by the user after 14 s (PC needed): not a fault |
| 10-12 15:17 | boscaglia, serpentine, variant `cruise_state_cache` | 99% in 7.0 min, 39 goals |
| 10-12 15:27 | boscaglia, serpentine, variant `event_driven_planning` | 99% in 7.5 min, 39 goals |
| 10-12 15:52 | boscaglia, serpentine, variant `ground_from_grid` | 99% in 7.4 min, 39 goals |
| 10-12 16:04 | boscaglia, serpentine, variant `sleep_between_turns` | 99% in 7.5 min, 39 goals |
| 10-12 16:16 | boscaglia, serpentine, variant `event_driven_planning` | repeat: 99% in 8.1 min, 39 goals |
| 10-12 16:31 | boscaglia, serpentine, variant `ground_from_grid` | repeat: 99% in 7.8 min, 39 goals |
| 10-12 16:42 | boscaglia, frontier seen, variant `frontier_beyond` | 100% in 7.7 min, 58 goals |
| 10-12 16:54 | bosco_fitto, serpentine | first Isaac run on bosco_fitto: 99% in 8.9 min, 34 goals |
| 10-12 17:06 | boscaglia, frontier unseen | repeat of 14:35: 98% in 6.2 min, 34 goals |
| 10-12 17:16 | boscaglia, serpentine, `--seen-range 1.5` | 97% in 8.4 min, 40 goals (03-12: 97% in 8.2 min) |
| 10-12 17:35 | bosco_fitto, frontier unseen | 100% in 9.7 min, 38 goals |

The variant of a mission is at the end of its `[CONFIG] SWITCHES` line (`variants=...`).

---

## During the mission

```bash
python3 tools/live_viewer.py                   # in a second terminal: the latest mission, live
python3 tools/live_viewer.py 28-10-2026_14-23-50 --replay --speed 20   # a finished mission, replayed
```

A single figure with everything on it: map seen so far (red obstacle, green free), latest scan in the light-blue box, mission area (green dashed border), serpentine (violet), PRM graph, path taken (blue, dashed = GraphNav), planned path (orange), goal (star), point where the frontier stops (X) and allowed advance (thick green), robot (arrow), correction of the return to wp_0 (crimson). On the right phase, attempt, decision, frontier, progress, battery, return to wp_0 and the last useful log lines. It only reads the files the mission already writes: it does not slow it down and cannot stop it. Keys: `f` follow the robot / whole mission, space pause, `q` quit.

## After the mission

```bash
python3 tools/mission_report.py                        # report of the latest mission (or: mission name, --all)
python3 tools/mission_viewer.py 13-10-2026_12-40-38    # scans, global map and graph, interactive (--png <dir> to export)
python3 tests/test_replay.py --missions <mission>      # replay the scans through today's code
python3 tests/test_replay.py --all --distribution halton --seed 7   # same scans, another graph
```

- **`mission_report.py`**: one page with area, goals, timings, smoothness of the motion, gaits and tilts, frontier stops, return to wp_0, and the **test checks** (OK / CHECK / NOT TRIGGERED / DECISION).
- **`mission_viewer.py`**: the figures are made here, afterwards; during the mission the robot draws nothing.
- **The long tests** run on request (minutes). `test_e2e_loop.py`, `test_mission.py`, `test_cruise.py`, `test_any_goal.py` and `test_replay.py` are on today's mission (06-12); the tools built on them (`bench_cruise.py`, `profile_cycle.py`, `replay_cruise_ends.py`) reviewed on 08-12.
- **`test_replay.py`**: checks a change without the robot, on the real scans of 10 missions (`--all`, about 1.5 minutes; 6 of them in git, 12-10 14:10 and 14:23 and 13-10 11:56 and 12:27 only on the PC that recorded them): invariants that must always hold, and comparison with the reference behaviour (`replay_reference.json`). The graph is today's (random nodes, fixed seed: the lattice of the October missions no longer exists); with `--distribution`, `--density`, `--seed`, `--min-edge`, `--max-edge` it replays the same scans with another graph, and the final table (paths found, length, edges per path, graph time) is compared with that of the default.
- **`test_e2e_loop.py`** (~1.5 min): one attempt towards a goal point against the fake robot of `fake_world.py`, in the cases neither simulator makes: a person stepping in, a fall with and without getting up, a corridor with the goal behind, a bug in the planning thread.
- **`test_frontier.py`**, **`test_serpentine.py`**, **`test_any_goal.py`**: the frontier goals; the serpentine goals (a refused goal never chosen again, one failure per point); any node of the graph as the goal, reached or refused, never a hang (~8 min, on request).
- **`test_travel.py`**: towards a goal of either source: the route of the visit as a cost in the path search, cruise or GraphNav.
- **`test_coverage.py`**, **`test_errors.py`**, **`test_sim_core.py`**: the area seen; the error rules; the simulator without the SDK.
- **`test_cruise_rules.py`**: the rules of the cruise: where the robot is along the plan (also when the path comes back over the edge being walked), the change of goal while walking, forward or backward, the edge closed by the frontier, the scan bundles saved without the planner waiting.
- **`test_path_command.py`**: the multi-point path command of the continuous motion (`motion.PathCommand`) against `fake_spot.py`, a fake Spot with a simulated clock that reads the real command protos: corner without stopping, new sends while walking, dead man, stop, goal blocked, network errors.
- **`test_cruise.py`** (~3 min): how the robot moves in cruise, the only check of the smoothness of the motion: speed and line on open field, path changes while walking, a goal inside a box left while walking, the next goal within the arrival tolerance, three goals in one cruise never standing still, goals done because their surroundings are seen.
- **`test_mission.py`** (~10 min): the whole mission (the real `run.main()`) with the fake robot and GraphNav: exploration and fiducial, forced failures and a fall after GraphNav, return to wp_0 stuck, low-battery return, start closed all around, correction of the return to wp_0 on the tag, emergencies (exception, Ctrl+C, a bug in the planning thread).
- **`compare_logs.py`**: compares the logs of two versions (`E2E_LOG_DIR=<folder> python3 tests/test_e2e_loop.py`, same for `test_mission.py`), removing times and durations: a change that must not alter the behaviour must give identical logs.
- **`preflight.py`**: checks that the modules are consistent with each other.

Every change is checked before going on the robot with the fast tests (`test_errors`, `test_log`, `test_path_command`, `test_coverage`, `test_frontier`, `test_serpentine`, `test_travel`, `test_cruise_rules`, `test_sim_core`), `tools/behaviour_snapshot.py check ... --parts perception` (the perception on recorded real scans, identical or explained), the missions of `tools/sim_missions.sh` in the kinematic simulator, then Isaac Sim, and `preflight.py`.

---

## Conventions

- **Coordinates**: Spot's VISION frame. x, y and heading are relative to the pose at mission start (`env.set_origin`); heights to the ground height at start-up (`mission_z0`), because Spot measures them from where it was powered on.
- **Mission area**: length forward, width to the left of the robot at power-on; the robot on one of the points of the area (`--start`), 1 m inside the borders near it.
- **GraphNav waypoints**: `wp_0` at the start, then numbered in order (`wp_1`, `wp_2`, …).
- **Log**: every line has a tag in square brackets (`[ATTEMPT]`, `[FRONTIER]`, `[BLOCK]`, `[GRAPHNAV]`, `[TIMING]`, …), which stays stable: messages may change, tags do not. Missions before 30-10-2026 have Italian logs (`[FRONTE]`, `[BLOCCO]`, `[TEMPO]`, …); the tools read both.
