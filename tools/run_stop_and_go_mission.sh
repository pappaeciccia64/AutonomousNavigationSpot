#!/bin/bash
# The mission with the stop-and-go, as the main code had it until 25-11 (commit 6dc6cbe, the last
# one before the removal of the stop-and-go, b4ec990): a temporary worktree of that commit, the
# mission data folders of this checkout linked in, and run_mission.py run there with the
# arguments given.
#
#   varianti/tools/run_stop_and_go_mission.sh --rows 4 --cols 4            # on the robot
#   varianti/tools/run_stop_and_go_mission.sh --test                       # tests/test_mission.py there
#
# The worktree is removed at the end. Logs and maps go to MissionLogs/ and MissionMap/ of
# this checkout, as usual.
set -e
COMMIT=6dc6cbe
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
WT="$(mktemp -d /tmp/stop_and_go_XXXXXX)"
git -C "$REPO" worktree add --detach -q "$WT" "$COMMIT"
trap 'git -C "$REPO" worktree remove --force "$WT"' EXIT
for d in MissionMap MissionLogs graph; do
    [ -e "$REPO/$d" ] && ln -s "$REPO/$d" "$WT/$d"
done
echo "Stop-and-go mission: code of $COMMIT in $WT"
cd "$WT"
if [ "$1" = "--test" ]; then
    python3 tests/test_mission.py
else
    python3 run_mission.py "$@"
fi
