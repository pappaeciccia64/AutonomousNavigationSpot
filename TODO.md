# To do

Ideas, open problems and postponed decisions, with the data needed to take them. When
something is done or a decision is taken it is removed from here and goes into `CHANGELOG.md`,
with the reason: progress is read there, here only what is missing.

---

## For the Isaac session of Wednesday 09-12

Order (decided with the user 05-12):

0. **Bring the home PC's work over.** The user pushes from the home PC the local commits of
   05-12 (`9d3039a` .. `3213e46` and after). **Careful on the office PC:** `3213e46` takes
   `graph/` and the missions not selected out of git; where they are tracked (the office PC),
   `git pull` DELETES them from the disk. Before the pull: copy `graph/`, `MissionMap/`,
   `MissionLogs/` somewhere else; after it, copy them back (they stay untracked, `.gitignore`).
   The home PC keeps all of them on disk anyway. Then `python3 tools/preflight.py` and the fast
   tests.
   `varianti/` is in the repository since `d10f767` (before: its own git, ignored): on the office
   PC move the old `varianti/` folder away before the pull too, or git refuses to overwrite it.
   The old GitHub branch `varianti` is not needed any more: `git push origin --delete varianti`
   (user, 06-12).

1. **The cleanup of 05-12 onwards** (home PC, no Isaac until then; each block checked with fast
  tests, perception on the real scans and `tools/sim_missions.sh`): serpentine and frontier on
  boscaglia (`--length 14 --width 14 --seed 177747119 --density 5`) against the reference of
  03-12 17:14 (99% in ~7.3 min, 47 goals, 39 done, 7 excluded, ~129 waypoints).
2. **The refused-goal radius** (`frontier.FRONTIER_REFUSED_RADIUS_M`, 0.6 m, decided with the
  user 05-12): a goal that fails (`[... ] Goal ... not reached`, `goal_excluded_rest`) takes out
  the nodes within 0.6 m of it, for the frontier and the serpentine. The user's question: nodes
  in an obstacle the robot has seen are already out (occupied in the global map, or no path in
  the graph), so is the radius needed? It is only for failures the map does not explain (Spot
  "blocked", no progress, a fall, a passage that is wide enough on the map but the robot does
  not get in). To do: for every goal refused in the Isaac missions, read why it failed and look
  at the map around it. If every failure is explained by the map (the nodes near it occupied or
  unreachable after the failure), drop the radius: only the failed node refused, for both goal
  sources. The serpentine already gives up the point of a failed goal (05-12), so there the
  radius matters little.
3. **Isaac missions into the repository** (user 05-12, "for completeness"): a few Isaac Sim
   missions next to the 21 real ones (README, "Missions in the repository"), logs and scans
   only: `git add -f MissionLogs/<mission> MissionMap/<mission>/scans` and a row in the README
   table (world, goals, why). Candidates: boscaglia 03-12 17:14 (serpentine, the reference: 99%
   in ~7.3 min), the frontier on boscaglia of 03-12, one on bosco_fitto if there is one, and the
   serpentine + frontier of point 1 (the code after the cleanup). Not the kinematic ones (they
   are made again in minutes with `tools/sim_missions.sh`).
4. **To decide with the simulator** (sections below): the thresholds of a rotation on the spot;
   one segment sampling for the gait roughness (`occupancy_samples`); the retreat after a fall
   (check each leg with the safe frontier); later, the cruise as an object of its own.
5. **The HARD gait threshold** (user 06-12): `test_replay` fails one invariant, 2 legs of 13-10
   12:40 with the robot pitched 20-23 degrees come out MODERATE (plane slope 0.191 and 0.194,
   HARD from `gait.GAIT_MODERATE_SLOPE_MAX` 0.20, ~11 degrees). In Isaac (SIMULATOR.md, point 5):
   ramps of known slope (e.g. 8, 11, 14 degrees), the plane estimate against the true slope
   (`varianti/tools/slope_check.py`) and the `[GAIT]` level chosen. If the estimate reads low,
   lower the threshold (0.19 makes 16/16 steep legs HARD, 77 HARD legs of 352 instead of 63).
   Isaac does not tell whether HARD is needed (the simulator reads only the speed limit of the
   gait, not CRAWL nor the friction): the last word on the robot. Until then 0.20 stays and
   `replay_reference.json` is regenerated after the decision (`--update-reference` refuses
   while an invariant fails).

## Tests and tools: the review of 06-12 (one by one with the user)

- Fast tests reviewed, kept: test_coverage, test_frontier (split: test_travel.py), test_serpentine,
  test_cruise_along (now test_cruise_rules), test_path_command, test_errors, test_log, test_sim_core.
- **test_e2e_loop.py and test_mission.py: done 06-12.** The fakes of both in
  `tests/fake_world.py` (fake robot, world, local grid, GraphNav, `run_mission`), without the
  leftovers (frontier-only mode, navigate_to, cells). test_e2e_loop: S1, S3, S6, S7, S11, S19 on
  GoalAttempt towards a goal point (~1.5 min); S18 in test_errors. test_mission: worlds A, B, C
  (forced failures, fall after GraphNav, return stuck), D (battery), E (start closed), G (return
  corrected on the tag), F (emergencies), on goals and area seen (~10 min).
- **test_cruise.py: done 06-12.** Its four rules without the robot (the change of goal while
  walking, forward or backward, the edge closed by the frontier, the bundle saver) with
  test_cruise_along in the fast `test_cruise_rules.py`; 6 scenarios on goal points in one cruise
  (fake_world.GoalList as the goal source), ~3 min. Out: the box appearing (test_e2e_loop S3), the
  cruise through three cells (test_mission), the fall (test_e2e_loop S6/S7).
- **test_any_goal.py: done 06-12.** On goal points: random nodes of the graph given in order by
  fake_world.GoalList, the attempts and the cruise of fake_world.goal_scenario (shared with
  test_cruise), the truth of the fake world ("at least 0.30 m", as the robot's rule); the random
  worlds (fake_world.random_world) in metres, out of behaviour_snapshot; ~8 min. A hang is now a
  stretch of more than 180 s without a goal done or refused (the cruise goes through the goals).
- **test_replay.py: rewritten 06-12.** Today's graph (REPLAY_GRAPH: poisson, 9 nodes/m2, seed 1)
  on the mission area, robot and goal attached as in the mission (anchor_robot, anchor_node),
  the graph update at every attempt start; the gait check through the mission's own function
  (sample_terrain_between_points: plane, with the body; until 12-11 it read the old estimate).
  ~1.5 min with --all. **Pending a decision**: 2 legs of 13-10 12:40 with the robot pitched
  20-23 degrees come out MODERATE (slope 0.191, 0.194; HARD from 0.20); replay_reference.json
  is regenerated once the invariants pass.
- **The tools, one at a time (from 08-12).**
  - `behaviour_snapshot.py`: done 08-12. Parts `missions` and `cruise` removed (fake
    stop-and-go and cruise missions on cells, both gone); perception and replay stay. The
    comparison of the variants moved to `sim_missions.sh` (`VARIANTS=...`).
  - `mission_report.py`: done 08-12 (missions without cells, counters of the cruise).
  - `sim_sensor_viewer.py`: done 08-12 (it crashed without cameras).
  - `bench_cruise.py`, `profile_cycle.py`: done 08-12 (scenarios on goals, one copy).
  - `replay_cruise_ends.py`: done 08-12 (it runs; docstring).
  - `bench_graph.py`: done 08-12 (it runs, nothing to change).
  - `varianti/tools/bench_edges.py`, `bench_refresh.py`: done 08-12 (they run at the tag
    `switches-before-cleanup-2026-11-20` with `varianti/tools/run_at_tag.sh`).
  - `varianti/tools/try_path.py`: done 08-12 (no --stop-and-go, --sim added).
  - `percorso/step03_edges.py` (local, not in git): done 08-12 (the mission area from the log).
  - The empty `graph/` folders of the simulator checks: not DATA_ROOT, a link in the session's
    own check script (fixed 08-12).

## Hand-off 03-12 (office PC, afternoon): where the cleanup stands

Decided 03-12 with the user: **clean the code first, then new work.** Done today (CHANGELOG
03-12): one test for "goal already seen" (serpentine 8.7 -> 7.0 min); Gian's `missionLog.py`
brought here (gian-branch d6a2eca, applied as a diff: the two repositories share no history;
what it broke fixed); one log switch (`missionLog.LOG_ENABLED`); **the cell mode deleted** (step A
below), serpentine the default goal source, frontier kept.

**Validated in Isaac 03-12** (boscaglia, `--length 14 --width 14 --seed 177747119 --density 5`):
after step A serpentine 7.5 min (13:47; a GraphNav at the end of the first row, way 8.1 m just
over the 8 m threshold), frontier 6.6 min (13:57).

**How we work now (added 03-12)**
- Pushes only from PyCharm by the user (account pappaeciccia64): on the office PC terminal git
  goes through `gh`, logged in as Gian. Claude commits locally only.
- Gian's repository is the local remote `gian` (GennaiG00/AutonomousNavigationSim): his
  `gian-branch` is merged here; after this, he starts again from `continuous-motion`.
- `andrea-branch`: our code goes there (one commit) when the cleanup is done, for Gian to review.

**Next steps of the cells out** (each: fast tests, Isaac serpentine + frontier, commit, push):
1. *The goal is a point*: **done 03-12 (step B, CHANGELOG)**, Isaac 14:34 OK (8.0 min, 99%).
2. *The mission area is a rectangle*: **done 03-12 evening (step C, CHANGELOG)**, with steps 3
   (waypoints by position only) and most of 4 (viewers, summary, mission_report, progress in
   goals done and area seen). The lattice graph went with it (git `af95d6d`). Isaac 16:06
   (serpentine) and 16:26 (frontier) OK; still to see: odd sides, `--start centre` with the
   frontier, the bosco_fitto world.
3. *Names and messages*: **done 03-12 evening (step D)**; the only "cell" left are the grid
   cells of the scans and the history in comments.
4. *Long tests* (`test_mission`, `test_e2e_loop`, `test_cruise`, `test_any_goal`, `test_replay`):
   built on the cell mode, broken since step A; to adapt to the serpentine (the general
   mechanics: cruise, rotations, blocks) or drop the parts about cell rules. `test_mission.run`
   already takes `--length/--width` (the fast tests use it); `test_replay.mission_setup` and
   `mission_area` read old and new logs, its replay loop still uses cells (`node_cells`,
   allowed cells). `behaviour_snapshot --parts replay` goes through it.

**Seen range (03-12, CHANGELOG)**: `config.SEEN_RANGE_M` / `--seen-range`, off by default. Isaac
boscaglia: serpentine 1.5 m 97% in 8.2 min against 99% in 7.3 (+12%); frontier 1.5 m (17:36) 100%
in 14.7 min against 7.4 (x2): 123 goals instead of 70, 140 m instead of 73, ~96 frontier nodes per
choice instead of 64, 2 GraphNav trips to pockets at the end, 2 cruises ended "too far from the
path" (11 and 14 cm, never seen before: to look at). The frontier takes the nearest node: with a
narrow seen band every goal uncovers little. Before 1.5 m with the frontier: choose by unseen
area gained against cost (or frontier clusters), not the nearest node. Still to see: bosco_fitto;
on the real robot the gain (Isaac's sensor is valid at any distance). Then decide the default.

**Code cleanup, file by file (decided 03-12: no new features meanwhile)** -- 05-12 (home PC,
no Isaac): the whole `spot_explorer/` done (mission/, missionLog, records, config, planning/,
perception/, graphnav/, robot/; CHANGELOG 05-12), 18273 -> ~17370 lines, committed locally up to
`f595932` and after (not pushed: the user pushes). Every block checked with the fast tests,
`behaviour_snapshot --parts perception` (identical) and `tools/sim_missions.sh`; the refactors
also against the previous commit on real scans (tools/saved_scan.py decoding; the graph chain
on 40 scans of 04-11 14:08). Docs aligned (FIELD_TEST, SIMULATOR, README). Left:
- **the long tests** (`test_mission`, `test_e2e_loop`, `test_cruise`, `test_any_goal`,
  `test_replay`) still on cells, and the tools built on them (`bench_cruise`, `profile_cycle`,
  `replay_cruise_ends`): adapt to the serpentine (the general mechanics: cruise, rotations,
  blocks, returns) or drop the parts about cell rules -- with the user, after the cleanup;
- **the mission data tracked in git** (`graph/`, `MissionMap/` of October): which ones
  `test_replay` needs; untrack the rest (user's choice). The sim missions also write into
  `MissionMap/` and `MissionLogs/` (untracked);
- `sim/`, `spot_explorer/sim/` (Gian's): only the `# FIX/ADD dd-mm` marks agreed with him.

**Planning period** (later, on the real robot): 0.4 s stays (1.0 s worse in Isaac 30-11); the
switches `SETTLED_EDGES`, `SLOPE_ONCE` (off) cut the edge phase, ~70% of the cycle, for the CORE.

**After the cleanup, with the simulator: the thresholds of a rotation on the spot** (user 05-12:
write it down, work on it when it can be validated; different thresholds may be right if they
serve different behaviours). "When is a rotation made on the spot (and checked) instead of
while walking" has three values today: 10 deg at the start with the robot standing
(`geometry.ROTATION_CHECK_MIN_DYAW_DEG`, used by the command as `motion.LEG_START_IN_PLACE_DEG`),
35 deg at the start of a new command while walking (`motion.PATH_START_IN_PLACE_DEG`: a new send
halfway through a turn must not stop the robot), 60 deg at a node of the path
(`motion.PATH_TURN_IN_PLACE_DEG`). Checked 05-12: no gap today, every rotation the command makes
on the spot is checked by the planner (it checks beyond 10 deg at the start, beyond 60 deg at a
node). To see in Isaac: whether one rule (or two, standing/walking) does as well.

**To decide: one sampling of a segment** (found 05-12). The occupancy of an edge is checked on
`edge_evaluation.occupancy_samples(d)` = max(5, ceil(10 d) + 1) samples; the roughness of the
edge for the gait (`_compute_edge_weight`, and `tools/gait_trial.py` that mirrors it) on
max(5, int(10 d)): up to 2 samples fewer on the same segment. One rule would change the
roughness p90 a little (the gait choice): to decide, then check in the simulator.

**After the cleanup: the retreat after a fall is blind** (found 05-12). It backs along the track
walked (`recovery.retreat_along_traveled_path`) without checking the legs on a fresh scan: the
check existed but nobody passed it the scan, so it never ran (removed 05-12, git `d122c14`). To
decide: check each leg on the planner's snapshot (the safe frontier, one rule) before backing up.

**After the cleanup: the cruise as an object of its own** (decided with the user 05-12, not
before the Isaac check of 09-12). `GoalAttempt` is one object made of three files through mixins
(`class GoalAttempt(ScanSteps, CruiseSteps)`): `CruiseSteps` (attempt_cruise.py, ~1150 lines)
reads and writes the attempt's state on `self` (target_x/y, goal_id, robot_node_id, scan, snap,
polyline, path_waypoints, tried_goals, _block_chain, _pending_visit, ...), defined in
goal_attempt.py. To understand the cruise one has to know attributes spread over three files.
The state of one cruise is already in `_CruiseRun` (`c`). Next: a `Cruise` object with its own
state, given by the attempt only what it needs (goal, graph, clients) and giving back the
outcome; `ScanSteps` the same. Touches almost every method of the cruise: do it with the
simulator at hand.

**Found 03-12, to discuss after the cleanup**
- GraphNav threshold: on a 14 m area the change of row falls at 8-9 m, right at
  `GRAPHNAV_MIN_WAY_M`; with zero drift in the simulator it is only a stop. Also the way is
  measured from two starts (planning thread from the node ahead, mission loop from the robot):
  12:40:17 one said GraphNav, the other cruise.
- Return to wp_0 after the frontier (13:57): 218 s, GraphNav path 68.5 -> 48.5 m with 25
  shortcuts of at most 3 m, for a robot 11.6 m from wp_0. Longer shortcuts, or a cruise back on
  the global map then GraphNav for the last stretch.
- Frontier: fast to 75% seen, then pockets left behind (two GraphNav trips at 11:38).
- Turning after a GraphNav arrival (`toward_goal` faces the goal of that trip, then 90-110 deg
  to the next one).

---

## Hand-off 30-11 (from the home PC to the office PC)

What was discussed and decided with Andrea up to 30-11, for whoever goes on from here.

**How we work now**
- One branch, `continuous-motion`: `git pull` before working, push when a step is verified. No
  `Co-Authored-By` lines in commits.
- Tests: only the fast ones after a change (`test_errors`, `test_log`,
  `test_path_command`, `test_coverage`, `test_frontier`, `test_serpentine`, `test_travel`, `test_cruise_rules`, `test_sim_core`, plus
  `tools/behaviour_snapshot.py check ... --parts perception replay`). The long fake-robot tests
  (`test_mission`, `test_e2e_loop`, `test_cruise`, `test_any_goal`, cruise reference, snapshot
  missions) only when Andrea asks. Validation = real missions in the simulator: here
  `tools/sim_missions.sh` (kinematic, a few minutes), then Isaac Sim.
- Code taken from Gian's simulation (`spot_explorer/sim/`, `sim/`, the sim tools): every change
  marked on the line with a dated `# FIX dd-mm:` / `# ADD dd-mm:` comment (Gian's request). The
  rest of the code: no history in comments, it goes in `CHANGELOG.md`.
- `andrea-branch` (Gian's repository): only when `continuous-motion` is clean, as one commit
  bringing the code there, for Gian to review before `main`. Not yet.

**Point 3: update only what is new (to cut the planning time on the CORE)** -- done, all OFF
- `edge_evaluation.SETTLED_EDGES` (+ `SETTLE_COVERAGE`, `SETTLE_NEAR_M`): an edge seen well is not
  checked again unless the occupancy changes near it. `edge_evaluation.SLOPE_ONCE`: the slope
  profile of an edge (the costly part) is computed once, when the scan first sees it.
  `planning_cycle.PLAN_PERIOD_S` (0.4 s): a scan + plan every 0.4 s.
- Measures in the kinematic simulator: see `CHANGELOG.md` 28-11 / 30-11. In short: the big lever
  is the period (1.0 s: 2.5x fewer cycles, the same missions); the edge options cut the `edges`
  phase. To try in Isaac, then on the CORE (where the cycle was ~0.4 s, at the limit of the
  0.4 s period): period 1.0 s with the edge options on, compared with today.

**Point 4: the mission cells out of the main code** -- (03-12: steps 1, 2 and the cell mode done;
the rest in "Hand-off 03-12" above) agreed, to do, in steps (fast tests +
simulator missions after each, then push):
1. Mission area in metres: `--width`/`--length` instead of `--rows`/`--cols`; same frame (origin
   and heading of the robot at power-on) and same start positions (corners, centre, mid sides).
2. Goals: two interchangeable modes, to compare in the simulator: `--goals frontier` (as today)
   and `--goals serpentine` = points sampled along the serpentine every 2 m (strips 2 m apart;
   both parameters), visited in order in cruise without stopping; a goal whose area is already
   seen is skipped; a goal on an occupied point becomes the nearest FREE graph node reachable
   from the robot (Dijkstra) within 1 m of the point, otherwise it is skipped.
3. The attempt goes to a point (the goal node), not to a cell (today the cell plus a forced goal).
4. Progress and end from the area seen (already there: `[COVERAGE]`, end at 97% with the frontier).
5. GraphNav waypoints by position, not by cell: a far goal (way longer than ~4 m) = GraphNav to
   the waypoint nearest to the goal, then the cruise.
6. The cell mode (`cell_rules.py`, `exploration.Mission`, `cells.py`) moves to `varianti/`,
   still runnable for comparison. Then the viewers (`live_viewer`, `mission_viewer`), the
   summary, the docs.

**Open, to discuss with Andrea**
- Cleanup: the `# ADD 26-11` / `# FIX 26-11` markers in our own code (`tools/live_viewer.py`,
  `tools/mission_viewer.py`, `mission/planning_cycle.py`, `mission/frontier.py`) were put there
  by mistake: the markers are only for Gian's simulation code. Out, the history is in
  `CHANGELOG.md`.
- Point 2, `test_e2e_loop` S13 "random jittered" (blocked in a wall gap): the trajectory cuts a
  corner 15 cm beside node 819, the plan still asks to go back to that node with a 25-110 deg
  turn 11 cm from the wall, the swept check refuses it, 3 times = blocked on the spot. Proposed
  fix (rule: a node passed within 0.20 m that is not the goal counts as reached; the usual
  checks still decide): branch `wip-node-passed-beside` (3dff322), NOT merged; S13 x10 with it:
  10/10 (without: 4/8, 4/6, 1/4 failures).
- Gian's TODO "build the graph once": the graph is already built once per mission (0.2 s);
  once for all missions makes no sense while the area is tied to the start pose.

## Plan from 30-11 evening: order and who

Two Claude sessions work on the same tree, each on its own files (they agree before touching
the other's): the **planner session** (`planning_cycle`, goals, cells, Dijkstra) and the
**motion session** (`motion`, GraphNav, viewers, summary). The **user** runs the Isaac missions
and decides; Andrea and Gian review. After every step: fast tests only, then an Isaac mission
(boscaglia, 7 x 7, seed 177747119, cells and frontier) read by both sessions. Rule for every
change: general logic, no code for one special case; where two places decide the same thing,
one decision.

1. **Close today's round** (user + both): validation mission of the rotation rules of 30-11
   evening (one decision per edge, the rotation checked again where it was decided); if it is
   good, local commit, then push of `continuous-motion`.
2. **Cruise or GraphNav, one decision** (motion session): one function for cells and frontier,
   used by the mission loop and by `_prepare_next_cell`; GraphNav for long ways only
   (provisional threshold 8 m instead of 4, to be set in the field with `drift.csv`); GraphNav to
   the waypoint nearest to the GOAL, never when the robot is already there (so the waypoints by
   position, `map_recording.nearest_waypoint`, come here already; step 5 of 3 then only takes the
   cell out of `create_default_waypoint` and `get_all_manual_waypoints_with_cells`). Idea to weigh: also
   after many metres walked in cruise without a GraphNav localization.
3. **The cells out** (Point 4 above): steps 1-3 planner session (area in metres; serpentine and
   frontier goals behind one interface; the attempt towards a point), then steps 5-6 motion
   session (waypoints by position on the new interface; cell mode into `varianti/`; viewers,
   summary, docs). Requirements from 30-11: the next goal where much is still unseen, not "the
   next cell not closed" (14:52: three goals in 6 s, each cell closed by what the robot saw
   while walking); decide which side of the frontier is the goal (the seen free node next to the
   unseen, as today and as in Yamauchi 1997, or the first unseen node).
4. **Logic reviews**, after the cells, before the cleanup (planner session unless noted):
   - goals: how they are chosen and moved while walking (next goal prepared in the thread, cell or
     area closed because seen, change in the middle of an edge, hairpins);
   - planning from the node just reached: when the robot reaches a node, `path_progress` puts it
     on the next edge of the old path at once, and a new goal is planned from the node after it
     (Isaac 30-11 18:21:14, density 3: at node 600 the new path went from 559, behind, and back:
     18 s turning). With "decisions at the nodes" the new path should start from the node reached;
     also `_prepare_next_cell` (start_node);
   - default density: 5 nodes/m2 looked as good as 9 with half the edge work (18:02); to decide;
   - the places where two parts of the code decide the same thing (30-11: planner and command on
     where the robot is; cruise preparation and frontier loop on GraphNav; goal chosen from the
     robot and path from the node ahead): find them all;
   - the rotation rules as a whole (exits closed for a turn, side in the command, one decision
     per edge), with the motion session;
   - Dijkstra: where and how it is used (path, goal choice, reachability over the whole graph at
     every choice), its cost on 3000 nodes (~0.25 s on the laptop for a far goal), A* or a search
     limited around the robot;
   - scans: the period (30-11: 0.4 s stays, 0.8 and 1.0 s worse: up to 12 cm from the line, stops
     "too far from the path") and updating only what is new (`SETTLED_EDGES`, `SLOPE_ONCE`):
     measured in Isaac, then on the CORE; a mission at 6 nodes/m2 against 9.
5. **Safety margins** (user + Andrea decide, planner session measures): 0.30 m from the centre
   (5 cm of air on the sides) and the 10 cm off the line the cruise tolerates, for the real robot.
6. **Simulator GraphNav** (motion session, with Gian: it is his code, `FIX`/`ADD` markers): some
   odometry drift and a correction when GraphNav localizes (like Spot's loop closure), so the
   simulator says something about the cruise/GraphNav threshold.
7. **Cleanup** (both, each on its files): the `ADD`/`FIX 26-11` markers in our code (above);
   general cleanup on the reviewed logic; branch `wip-node-passed-beside` superseded (S13 6/6
   with the rule of 30-11) to be deleted if Andrea agrees; `test_path_command`: the fake robot
   mixes real and simulated clock (fails at random with the machine loaded, Isaac on).
8. **Logs**: done 03-12 (Gian's `missionLog.py` brought here, one switch; CHANGELOG).
9. **andrea-branch** (planner session, when the user says): the code after 7, one commit.
10. **Literature** (planner session, any time): work close to ours (frontier exploration,
    Yamauchi 1997; graph planners with continuous motion on legged robots: GBPlanner/CERBERUS on
    Spot, TARE, FUEL; coverage), with the definitions of frontier; written up as a document.
11. **Viewers** (motion session, optional): the unseen side of the frontier too, in another colour.
12. **In the field**: the list below (grass, GraphNav mobility parameters on returns, battery
    threshold) plus the drift at GraphNav arrivals for 2, the period and edge options on the CORE.

---

## In the field

Until the grass is handled:

- Start on low or bare ground, never inside tall grass: 28-10 13:50 (return blocked), 14:17 (no cell reachable, 21 s), 14:19 (3 cells). The log now says so: `[END] No cell reachable from the start`.
- Full battery: on 28-10 14:23 it started at 66% and ended at 37%, a few minutes from the automatic return at 30% (consumption 1.15–1.19 %/min, 0.18–0.19 %/m).
- Marker 1–2 m from the start, not moved during the whole mission.

---

## Decisions with the data of 28-10

| Question | Data of 28-10 | Decision |
|---|---|---|
| **Odometry drift** | 14:23: **1.09 m in 26 min on the tag**, 0.92 m on GraphNav; 13:50: 0.19 m after 4 min | Far above the 0.3 m threshold: the correction of the global maps must be done (main work, point 3). |
| **Low-battery return threshold** (30%) | 1.15–1.19 %/min, 0.18–0.19 %/m; return to wp_0 of 14–21 m cost 1 point | The return costs little: 30% has a wide margin, it could go down to 20–25%. To be decided with bigger missions. |
| **Gaits** | HARD on calm legs (below 8°): 6 (13:50), 9 (14:23) | Little time lost; to be reviewed with the cruise data. |
| **GraphNav breadcrumbs every 0.75 m** | Map download 76–94 s at the end of the mission | To try 1.0–1.5 m. |

---

## Main work

1. **Grass and obstacles that "move"** from scan to scan. The main problem of 28-10: vegetation is seen as a wall, in our map and in GraphNav's obstacle avoidance.
   - *Labelled data of 28-10* (the robot knew where the tall grass was):
     - 13:50, start in a patch of grass and cells (7,0)-(7,1) of grass. Obstacles around the start: median height 0.11 m above the ground (95% below 0.48), intensity 19 against 54 of the free ground. In the corner 0.06 m and intensity 19 on the "free" too (all lawn). In the rest of the mission 0.18 m (95% below 0.99), intensity 21 against 70. First attempt blocked next to the start (122 cells out of 800 under the body became obstacle as soon as the robot turned).
     - 14:17, start in the middle of the grass: obstacles on 54–67% of the cells seen around the robot, 4–15 cm high, intensity equal to the ground; no cell reachable.
     - 14:19, grass ahead (cell (0,3): obstacles 34%, median 0.12 m) and bushes on the left ((1,0)-(1,1): 58–76%, median 0.5–0.7 m, 90% above 1.1 m). On the final map, with a 0.25 m margin (the frontier's) no passage to (0,3); with 0.15 m 74% of the cell becomes reachable. It was not the density of the graph.
   - *Spot's side, under our map* (checked 03-11 on the SDK 5.2 protos and docs):
     - **GraphNav does not use our `MobilityParams`.** `navigate_to` takes none; on each edge it uses the edge's `mobility_params`, fixed at recording time by `RecordingEnvironment.edge_environment`. We pass only `waypoint_env` (`graphnav/map_recording.py`): on all 2186 edges of the 15 graphs in the repo `mobility_params` is empty. So during the GraphNav returns the foot obstacle avoidance is ON (Spot's default), the very `no_step` that sees grass as obstacle and that we turn off everywhere else. Possible cause of the `STUCK` of 13:50 (return to wp_0, stopped after 33 s at 0.63 m), not proven: the log had only the status. From 03-11 the log gives `stuck_reason`, `blockage_status` and `route_following_status` (CHANGELOG). Candidate fix, behind a switch: our `obstacle_params` in `edge_environment` (only for maps recorded after it).
     - **`ground_clutter_mode` does NOT help**: `GROUND_CLUTTER_FROM_FOOTFALLS` makes objects below 30 cm not stepped on during recording into obstacles. Leave it unset.
     - **`obstacle_avoidance_padding`** (body): never set by us, so 0 is sent. The docs give no default; the SDK example `fiducial_follow` sends 0.001 to have almost none, which suggests 0 = robot default. The "~7.5 cm" quoted before is not confirmed. Only a field test gives the value.
     - **Hazard Avoidance Service** (`TYPE_PREFER_STEP_ON`): it clears hazards of the same service, not the stereo classification behind `obstacle_distance`; "prefer" types only in autonomous navigation. Not a way for grass.
     - **`MobilityParams.hazard_detection_mode`** (semantic hazards, needs a CORE I/O; `COST` = areas to avoid instead of blocking obstacles): never set by us. To check if it is on by default on our robot, if it has a CORE I/O.
   - *Goal*: low vegetation (a few cm, low intensity) crossable or with a reduced margin; bushes above ~0.5 m stay obstacles. A rule tried first as a variant (`varianti/`), on the replay of these missions. Also on 26-10: 24% of the low obstacles had the intensity of the ground, against 5% of the tall ones.
2. **Drift correction in the global maps**, with `drift.csv` and the starting fiducial (1.09 m in 26 minutes on 28-10, 2.8 m in 15 minutes on 29-10): realign the global map with GraphNav's localizations, or forget old observations faster when the robot passes there again.
3. **Are the cells still needed?** See idea 5 below. On 28-10 they weighed: the "just outside" arrival makes it ambiguous where the robot is (cells (7,0)-(7,1) never attempted at 13:50, fixed); a corner of grass stays "to do" only because the grid splits it into two cells.

---

## Ideas to evaluate (28-10)

Not decided yet: first it must be said what exactly they do and how to prove they work.

1. **Goal chosen by us on the global graph, once exploration is over.** Today the goal is always the point of a cell to explore. A way is needed to tell the robot "go there" on a map already built, using the graph and the global maps instead of exploring again. It is a new way of use, not a change to the current loop: probably a separate script.
2. **Densify the graph in narrow areas, locally and dynamically.** Today the node density is decided once for the whole area (`MISSION_RANDOM_DENSITY`). Narrow gaps need more nodes, elsewhere they are time wasted. To be defined how a "narrow area" is recognized (the measured free space is already available) and whether the new nodes are added to the existing graph or the area is rebuilt. Tested on the replay before the robot. (On 28-10 14:19 the bottleneck was the grass, not the density.) Sweep test of 28-10 evening, case 65: 0.7 m gap between two walls without nodes on its line, cell missed. Case 88: robot stopped under the corner of an obstacle, from there no graph edge towards the cell (3 usable directions out of 24), cell missed although 87% reachable. With the new goal after a failed replan (28-10 evening) cases 65 and 88 succeed. Sweep test of the whole missions (40 hard worlds): the cells left open were all unreachable with a 0.30 m margin, except those of case 8: robot in a 0.65 m corridor between two walls, the grid nodes every 0.5 m fall too close to the walls and the graph does not get out (three cells missed).
3. **Recheck `find_best_point_in_cell`**, and then the big question: **are the cells still needed?** If the goal becomes a trajectory decided beforehand, the cell grid and all the attempt/frontier/rank logic become scaffolding that can be done without. It is the biggest change of the list: first the check of the function (there is already `tests/test_goal_selection.py`), then a written evaluation of what is gained and what is lost, then if anything the code.

4. **A* for the path search (later, not now; 19-11).** Ready as the local variant `a_star` (`varianti/a_star.py`): heuristic alpha x straight-line distance, admissible (no edge of the saved missions costs less than its length). Its test: same path cost in 191/191 random searches, 63% less search time; the search is ~15% of the planning cycle. Why it waits: on the replay of all missions (`test_replay --all`) the cost is always the same but in 4 attempts the path chosen among EQUAL-cost ones has one edge more -- A* explores in another order and breaks the ties differently, against the preference for long edges. Before using it: decide the tie rule (fewer edges at equal cost, or the same order as Dijkstra) and check it on the replay. For now Dijkstra stays (decision of 19-11).
5. **Without cells: a route instead of a grid (discussion of 19-11).** Ideas weighed and where they ended:
   - *Goal on the frontier* (a seen node with an edge to an unseen one, the one closest to the serpentine, chosen with one Dijkstra from the robot): the frontier moves with the robot (~2 m ahead), so the goal runs away at every scan, the path is 1-3 edges and the choice is myopic (a U of bushes). Weighed on 19-11 as the fallback for the zones left behind; since 26-11 it is the option `--goals frontier` (below), to compare in the simulator.
   - *Coverage (new area seen from a node) as a weight in the goal choice*: easy to count, hard to use well (mixed units to tune, overestimated behind obstacles, changes at every scan). Kept as the MEASURE of progress and the end condition: the "area seen" of `[PROGRESS]` does not need cells.
   - *Goal sliding along the serpentine, also through unseen space*: with fixed waypoints every ~2-3 m it is the cell centres in visiting order -- the goal is the same as today. What is really new is only the path: the distance from the route as a cost in Dijkstra, so that with the continuous motion the robot sweeps the strip of the visit while it walks.
   - So the experiment is that alone, with the cells kept: the variant `route_line` (the route cost with `--goals cells`; the frontier goals use it already), compared on fake missions by `varianti/tools/compare_route_line.py`. If it helps, removing the cells becomes a simplification of the code (cell choice, cell rules), not a change of behaviour. First result: little difference (CHANGELOG 19-11 evening).
   - Built anyway, as an alternative goal source for a wider sensing (lidar): since 26-11 the mission option `--goals frontier` (`mission/frontier.py`): Dijkstra from the robot with the route penalty, stop at the first frontier node; goals prepared while walking. With Spot's grid: short goals, slower. To try in the simulator (SIMULATOR.md) and with a lidar window.
---

## Code structure

Done (see CHANGELOG, 27-10 to 30-10): the `spot_explorer` package (`mission/`, `planning/`, `perception/`, `graphnav/`, `robot/`), parameters in `config.py`, records in `records.py`, tools in `tools/`, tests in `tests/`; everything in English, with `legacy.py` so the tools still read the Italian missions; the largest modules split by role (`CellAttempt` by phase, the PRM into graph, edge evaluation and statistics, `mission_graph` into nodes, graph and mission use).

Still possible, not urgent:
- also save in `scans/` the start-of-attempt, recovery and final scans as full bundles (today the viewer rebuilds them from the PRM views).
