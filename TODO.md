# To do

Ideas, open problems and postponed decisions, with the data needed to take them. When
something is done or a decision is taken it is removed from here and goes into `CHANGELOG.md`,
with the reason: progress is read there, here only what is missing.

---

## Isaac 10-12 (office PC): results, for the home PC

Rule (user 10-12): what cannot be validated in the office waits for the home PC; the office is for
Isaac missions, and the useful ones go into the repository (README, "Missions in the repository").
- Pulled on the office PC (point 0 below done), preflight and fast tests pass.
- Boscaglia, serpentine (14:45): 99% in 6.9 min, 39 goals, 7 refused, 109 m: as the reference of
  03-12 17:14 (7.3 min, 39, 7, 110 m). The cleanup changed nothing; no extra GraphNav trip (the
  serpentine bug left on the home PC did not show here).
- Boscaglia, frontier: seen (12:25, 14:25) and unseen (14:35) both 100% in ~6.5 min, 75% at 3.9 min
  (serpentine 5.0); unseen with 32 goals against 76. Return to wp_0 116-127 s (serpentine 78 s).
- HARD threshold (point 5): ramp 15% estimate <= 0.141; 20% 0.199-0.200, MODERATE and HARD in turn;
  25% 0.229 (reads ~8% low), HARD, Isaac's policy cannot climb it (stops at x ~2.3 m). Same as the
  kinematic preview. Decided: 0.20 stays until the robot (cannot be validated here).
- Refused-goal radius (point 2): every goal excluded today on boscaglia (7 + 4) was "no path in the
  updated graph"; in the 21 real missions all 77 exclusions are explained by the map (no path 40,
  live free space 20, frontier stops at an obstacle 13, confirmed block 4), none for no progress,
  a fall or Spot blocked (but they are of the cell code). User: keep it for now, maybe much lower
  (e.g. 0.3 m); decide at home.
- 12:36 (frontier unseen, 14 s): stopped by the user (PC needed), not a fault.
- Afternoon, all in the repository (README table), NOT analysed yet (to do at home): the timing
  variants on boscaglia serpentine (15:17 cruise_state_cache, 15:27 + 16:16 event_driven_planning,
  15:52 + 16:31 ground_from_grid, 16:04 sleep_between_turns; baseline 14:45, compare with
  `varianti/tools/cruise_timing.py`: all 39 goals, 7.0-8.1 min against 6.9, run-to-run spread
  ~0.5 min), frontier_beyond (16:42, against 12:25/14:25), bosco_fitto serpentine (16:54) and
  frontier unseen (17:35), frontier unseen repeated (17:06), `--seen-range 1.5` on boscaglia (17:16).
- Not done (next Isaac day): bosco_fitto with `--seen-range 1.5` (serpentine); boscaglia
  serpentine `--density 9` (against 14:45, for the default density).

## Hand-off 10-12 (home PC -> office PC, Isaac)

- `continuous-motion` pushed at `83ff6ea` (the cleanup 05-12 to 09-12). Before the pull on the
  office PC: point 0 below (move `graph/`, `MissionMap/`, `MissionLogs/`, the old `varianti/`
  aside, back after it; then `tools/preflight.py` and the fast tests).
- Today in Isaac: the HARD gait threshold on the ramps (point 5; `SIMULATOR.md` point 5:
  `sim/run_isaac.sh ramp_8deg|ramp_11deg|ramp_14deg`, mission `run_mission.py --sim --length 10
  --width 4 --goals serpentine --density 5`, then check 3 of `tools/mission_report.py`); the
  frontier on both sides (`--goals frontier --frontier-side seen`, then `unseen`; since 09-12 the
  frontier has no route line: only the frontier node cheapest for Dijkstra); the boscaglia
  reference (point 1).
- Left on the home PC, NOT committed: a fix of `mission/serpentine.py`. Its `choose()` computed
  the way with the route term (`costs_from(..., route=True)`): `Choice.length`, compared with
  `travel.GRAPHNAV_MIN_WAY_M` (8 m), grew with the distance from the line (6.00 -> 9.50 on a
  test lattice), so near goals could go by GraphNav. Until it is in, the serpentine may make a
  few GraphNav trips too many. Pending with it: `test_mission` world A found its "GraphNav trip
  to a far goal" only through that bug; proposal: `GRAPHNAV_MIN_WAY_M` 5 m in that test.
- The file-by-file review of the main code goes on after Isaac: done `run_mission.py`,
  `mission/run.py`, `exploration.py`, `frontier.py`; next `serpentine.py` (the fix above),
  `travel.py`, `goal_attempt.py`, `attempt_scan.py`, `attempt_cruise.py`, `planning_cycle.py`,
  then `planning/`, `perception/`, `graphnav/`, `robot/`, `missionLog`, `records`, `config`.
  `andrea-branch` only after the review and Isaac.

---

## For the Isaac session of Wednesday 09-12

Order (decided with the user 05-12):

0. **Bring the home PC's work over.** The user pushes `continuous-motion` from the home PC (the
   cleanup of 05-12 to 08-12, `9d3039a` .. `b14cf1d` and after) and deletes the remote branches
   `varianti`, `claude/costi-non-nodi`, `claude/easy-walk-snap-error-m19du2`. **Careful on the
   office PC:** `3213e46` takes
   `graph/` and the missions not selected out of git; where they are tracked (the office PC),
   `git pull` DELETES them from the disk. Before the pull: copy `graph/`, `MissionMap/`,
   `MissionLogs/` somewhere else; after it, copy them back (they stay untracked, `.gitignore`).
   The home PC keeps all of them on disk anyway. Then `python3 tools/preflight.py` and the fast
   tests.
   `varianti/` is in the repository since `d10f767` (before: its own git, ignored): on the office
   PC move the old `varianti/` folder away before the pull too, or git refuses to overwrite it.

1. **The cleanup of 05-12 to 08-12** (code, tests, tools: done, CHANGELOG; each block checked
  with fast tests, perception on the real scans and `tools/sim_missions.sh`), to validate:
  serpentine and frontier on boscaglia (`--length 14 --width 14 --seed 177747119 --density 5`) against the reference of
  03-12 17:14 (99% in ~7.3 min, 47 goals, 39 done, 7 excluded, ~129 waypoints).
2. **The refused-goal radius** (`exploration.GOAL_REFUSED_RADIUS_M`, 0.6 m, decided with the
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
   ramps of known slope (`sim/worlds/ramp_8deg`, `ramp_11deg`, `ramp_14deg`, 08-12; SIMULATOR.md
   point 5, with the kinematic preview), the plane estimate against the true slope
   (`varianti/tools/slope_check.py`) and the `[GAIT]` level chosen. If the estimate reads low,
   lower the threshold (0.19 makes 16/16 steep legs HARD, 77 HARD legs of 352 instead of 63).
   Isaac does not tell whether HARD is needed (the simulator reads only the speed limit of the
   gait, not CRAWL nor the friction): the last word on the robot. Until then 0.20 stays and
   `replay_reference.json` is regenerated after the decision (`--update-reference` refuses
   while an invariant fails).

---

## How we work

- One branch, `continuous-motion`. Claude commits locally, file by file, no `Co-Authored-By`
  lines; the user pushes.
- After a change: the fast tests (`test_errors`, `test_log`, `test_path_command`,
  `test_coverage`, `test_frontier`, `test_serpentine`, `test_travel`, `test_cruise_rules`,
  `test_sim_core`) through `~/spotSDK/test_runner/run_tests.py`, `tools/behaviour_snapshot.py
  check ... --parts perception` and `tools/sim_missions.sh`; the long tests (`test_mission`,
  `test_e2e_loop`, `test_cruise`, `test_any_goal`, `test_replay`) on request. Validation: Isaac
  Sim, then the robot.
- Gian's simulation code (`sim/`, `spot_explorer/sim/`, the `tools/sim_*` tools): every change
  marked on the line with `# FIX dd-mm:` / `# ADD dd-mm:`. The rest of the code: no history in
  comments, it goes in `CHANGELOG.md`.

---

## To decide with the simulator or on the robot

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

**Planning period** (later, on the real robot): 0.4 s stays (1.0 s worse in Isaac 30-11); the
switches `SETTLED_EDGES`, `SLOPE_ONCE` (off) cut the edge phase, ~70% of the cycle, for the CORE.

**Seen range (03-12, CHANGELOG)**: `config.SEEN_RANGE_M` / `--seen-range`, off by default. Isaac
boscaglia: serpentine 1.5 m 97% in 8.2 min against 99% in 7.3 (+12%); frontier 1.5 m (17:36) 100%
in 14.7 min against 7.4 (x2): 123 goals instead of 70, 140 m instead of 73, ~96 frontier nodes per
choice instead of 64, 2 GraphNav trips to pockets at the end, 2 cruises ended "too far from the
path" (11 and 14 cm, never seen before: to look at). The frontier takes the nearest node: with a
narrow seen band every goal uncovers little. Before 1.5 m with the frontier: choose by unseen
area gained against cost (or frontier clusters), not the nearest node. Still to see: bosco_fitto;
on the real robot the gain (Isaac's sensor is valid at any distance). Then decide the default.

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

**From the plan of 30-11, not gone through yet:**

- **Logic reviews:**
   - goals: how they are chosen and moved while walking (next goal prepared in the thread, cell or
     area closed because seen, change in the middle of an edge, hairpins);
   - planning from the node just reached: when the robot reaches a node, `path_progress` puts it
     on the next edge of the old path at once, and a new goal is planned from the node after it
     (Isaac 30-11 18:21:14, density 3: at node 600 the new path went from 559, behind, and back:
     18 s turning). With "decisions at the nodes" the new path should start from the node reached;
     also `_prepare_next_goal` (start_node);
   - default density: 5 nodes/m2 looked as good as 9 with half the edge work (18:02); to decide;
   - the places where two parts of the code decide the same thing (30-11: planner and command on
     where the robot is; cruise preparation and frontier loop on GraphNav; goal chosen from the
     robot and path from the node ahead): find them all;
   - the rotation rules as a whole (exits closed for a turn, side in the command, one decision
     per edge);
   - Dijkstra: where and how it is used (path, goal choice, reachability over the whole graph at
     every choice), its cost on 3000 nodes (~0.25 s on the laptop for a far goal), A* or a search
     limited around the robot;
   - scans: the period (30-11: 0.4 s stays, 0.8 and 1.0 s worse: up to 12 cm from the line, stops
     "too far from the path") and updating only what is new (`SETTLED_EDGES`, `SLOPE_ONCE`):
     measured in Isaac, then on the CORE; a mission at 6 nodes/m2 against 9.
- **Safety margins** (user + Andrea decide): 0.30 m from the centre (5 cm of air on the sides) and the 10 cm off the line the cruise tolerates, for the real robot.

---

## Variants to reconnect (varianti/, after Isaac, when one is wanted)

`python3 varianti/check.py` (08-12): all pass but `a_star` and `edge_by_edge_slopes` (the three
timing variants of SIMULATOR.md point 3 reconnected on 08-12).
- `a_star`: its hook points to a function gone in the cleanup (`PRM._path_heuristic`). A* waits
  anyway (idea 4 below).
- `edge_by_edge_slopes`: its test is `test_replay` with the variant on, so it fails with the
  HARD gait invariant (Wednesday, point 5), not because of the variant.

---

## With Gian

- `andrea-branch` (Gian's repository): our code as one commit, for Gian to review before `main`,
  when the user says (the cleanup is done).
- **Simulator GraphNav** (his code, `FIX`/`ADD` markers): some
  odometry drift and a correction when GraphNav localizes (like Spot's loop closure), so the
  simulator says something about the cruise/GraphNav threshold.
- Gian's TODO "build the graph once": the graph is already built once per mission (0.2 s);
  once for all missions makes no sense while the area is tied to the start pose.
- `sim/README_SIM.md:55`: `run_mission.py --sim --rows 2 --cols 3`, options gone on 03-12
  (`--length`, `--width`): his file.
- For his review of `andrea-branch`, after Isaac: the description of how the code runs and its
  flowcharts made again on today's code (serpentine and frontier, `GoalAttempt`, the cruise).
  The ones of 16-11 describe the cell code: `~/spotSDK/v2/codice_a_celle_16-11/`
  (`ciclo_esecuzione_spot_explorer.md`, `diagrammi_spot_explorer/`, outside the repository;
  `build.py` makes the diagrams from .dot with Graphviz and can be reused).

---

## Open, to take up again

- The "command expired" after 17-20 s of the missions of 09-11 14:30 and 14:36 on the CORE
  (their logs are in the repository): noted, not looked into.
- Branch `wip-node-passed-beside` (3dff322, on GitHub too): a node passed within 0.20 m counts as
  reached, for `test_e2e_loop` S13 (blocked in a wall gap). Superseded: S13 6/6 with the rules of
  30-11 (CHANGELOG 30-11), and S13 is no longer in test_e2e_loop since 06-12. To delete, local
  and on GitHub, if Andrea agrees.
- The `# ADD 26-11` / `# FIX 26-11` markers in our own code (put there by mistake: the markers
  are only for Gian's simulation code): 09-12 still 6, in `tools/live_viewer.py` (3) and
  `tools/mission_viewer.py` (3). Out, the history is in `CHANGELOG.md`.
- `test_path_command`: the fake robot mixes real and simulated clock (fails at random with the
  machine loaded, Isaac on).
- `tools/preflight.py --help` takes `--help` for the folder to check (it says PACKAGE MISSING).
- **Literature** (any time): work close to ours (frontier exploration,
  Yamauchi 1997; graph planners with continuous motion on legged robots: GBPlanner/CERBERUS on
  Spot, TARE, FUEL; coverage), with the definitions of frontier; written up as a document.
- **Viewers** (optional): the unseen side of the frontier too, in another colour.

---

## In the field

Until the grass is handled:

- Start on low or bare ground, never inside tall grass: 28-10 13:50 (return blocked), 14:17 (no cell reachable, 21 s), 14:19 (3 cells). The log now says so: `[END] No cell reachable from the start`.
- Full battery: on 28-10 14:23 it started at 66% and ended at 37%, a few minutes from the automatic return at 30% (consumption 1.15–1.19 %/min, 0.18–0.19 %/m).
- Marker 1–2 m from the start, not moved during the whole mission.

To measure there (sections below): the grass, the GraphNav mobility parameters on the returns,
the battery threshold, the drift at the GraphNav arrivals (`drift.csv`: the GraphNav threshold),
the planning period and the edge options on the CORE.

---

## Decisions with the data of 28-10

| Question | Data of 28-10 | Decision |
|---|---|---|
| **Odometry drift** | 14:23: **1.09 m in 26 min on the tag**, 0.92 m on GraphNav; 13:50: 0.19 m after 4 min | Far above the 0.3 m threshold: the correction of the global maps must be done (main work, point 2). |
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

---

## Ideas to evaluate (28-10)

Not decided yet: first it must be said what exactly they do and how to prove they work.

1. **Goal chosen by us on the global graph, once exploration is over.** Today the goal is always the point of a cell to explore. A way is needed to tell the robot "go there" on a map already built, using the graph and the global maps instead of exploring again. It is a new way of use, not a change to the current loop: probably a separate script.
2. **Densify the graph in narrow areas, locally and dynamically.** Today the node density is decided once for the whole area (`MISSION_RANDOM_DENSITY`). Narrow gaps need more nodes, elsewhere they are time wasted. To be defined how a "narrow area" is recognized (the measured free space is already available) and whether the new nodes are added to the existing graph or the area is rebuilt. Tested on the replay before the robot. (On 28-10 14:19 the bottleneck was the grass, not the density.) Sweep test of 28-10 evening, case 65: 0.7 m gap between two walls without nodes on its line, cell missed. Case 88: robot stopped under the corner of an obstacle, from there no graph edge towards the cell (3 usable directions out of 24), cell missed although 87% reachable. With the new goal after a failed replan (28-10 evening) cases 65 and 88 succeed. Sweep test of the whole missions (40 hard worlds): the cells left open were all unreachable with a 0.30 m margin, except those of case 8: robot in a 0.65 m corridor between two walls, the grid nodes every 0.5 m fall too close to the walls and the graph does not get out (three cells missed).
3. **A* for the path search (later, not now; 19-11).** Ready as the local variant `a_star` (`varianti/a_star.py`): heuristic alpha x straight-line distance, admissible (no edge of the saved missions costs less than its length). Its test: same path cost in 191/191 random searches, 63% less search time; the search is ~15% of the planning cycle. Why it waits: on the replay of all missions (`test_replay --all`) the cost is always the same but in 4 attempts the path chosen among EQUAL-cost ones has one edge more -- A* explores in another order and breaks the ties differently, against the preference for long edges. Before using it: decide the tie rule (fewer edges at equal cost, or the same order as Dijkstra) and check it on the replay. For now Dijkstra stays (decision of 19-11).

---

## Code structure

Done (see CHANGELOG, 27-10 to 30-10): the `spot_explorer` package (`mission/`, `planning/`, `perception/`, `graphnav/`, `robot/`), parameters in `config.py`, records in `records.py`, tools in `tools/`, tests in `tests/`; everything in English, with `legacy.py` so the tools still read the Italian missions; the largest modules split by role (`CellAttempt` by phase, the PRM into graph, edge evaluation and statistics, `mission_graph` into nodes, graph and mission use).

Still possible, not urgent:
- also save in `scans/` the start-of-attempt, recovery and final scans as full bundles (today the viewer rebuilds them from the PRM views).
