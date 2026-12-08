#!/bin/bash
# Quick check of a change: real missions on the kinematic simulator (sim/kinematic_server.py,
# no physics, a few minutes each), before the validation in Isaac Sim. For each world and goal
# mode: one mission with run_mission.py --sim, then its outcome (end lines, tracebacks).
#
#   tools/sim_missions.sh                                  # boxes and woods, serpentine and frontier, 6 x 8 m
#   WORLDS="boxes forest_hills" GOALS=frontier tools/sim_missions.sh
#   LENGTH=4 WIDTH=6 OUT=/some/dir tools/sim_missions.sh
#   VARIANTS=a_star,ground_from_grid tools/sim_missions.sh # with variants of varianti/ (run.py --list)
#
# The mission logs go to $OUT (default: a new folder under /tmp), and so do the mission data
# (MissionLogs/, MissionMap/, graph/: SPOT_DATA_ROOT), not into the repository with the real
# missions. Exit status 1 if a mission failed or printed a traceback.
cd "$(dirname "$0")/.." || exit 1
WORLDS=${WORLDS:-"boxes woods"}
GOALS=${GOALS:-"serpentine frontier"}
LENGTH=${LENGTH:-6}
WIDTH=${WIDTH:-8}
PORT=${PORT:-8771}
OUT=${OUT:-$(mktemp -d /tmp/sim_missions_XXXX)}
# The mission program: run_mission.py, or varianti/run.py with the variants on (same arguments after --).
if [ -n "$VARIANTS" ]; then RUN=(varianti/run.py --with "$VARIANTS" --); else RUN=(run_mission.py); fi
mkdir -p "$OUT"
export SPOT_DATA_ROOT="${SPOT_DATA_ROOT:-$OUT}"
bad=0
for w in $WORLDS; do
  for g in $GOALS; do
    python3 sim/kinematic_server.py --world "sim/worlds/$w.json" --port "$PORT" > "$OUT/server_${g}_$w.log" 2>&1 &
    sp=$!
    sleep 3
    log="$OUT/mission_${g}_$w.log"
    timeout 900 python3 "${RUN[@]}" --sim "127.0.0.1:$PORT" --length "$LENGTH" --width "$WIDTH" --goals "$g" > "$log" 2>&1
    rc=$?
    kill "$sp" 2>/dev/null; wait "$sp" 2>/dev/null
    tb=$(grep -ac Traceback "$log")
    echo "== $g $w: exit $rc, tracebacks $tb"
    grep -aE "\[FRONTIER\] End|\[PROGRESS\] End|\[COVERAGE\] End|\[EMERGENCY\]|blocked on the spot|^Cruises:" "$log" | cut -c1-160 | tail -5
    [ "$rc" -ne 0 ] || [ "$tb" -ne 0 ] && bad=1
  done
done
echo "Logs in $OUT${VARIANTS:+ (variants: $VARIANTS)}"
exit $bad
