#!/bin/bash
# A tool of an older version of the code, run on that code: a temporary worktree of the tag (or
# commit), the mission data folders of this checkout in place of the ones of that commit, and
# the script run there with the arguments given. The worktree is removed at the end.
#
#   varianti/tools/run_at_tag.sh switches-before-cleanup-2026-11-20 tools/bench_edges.py --max-scans 150
#   varianti/tools/run_at_tag.sh switches-before-cleanup-2026-11-20 tools/bench_refresh.py
#
# For the tools that compare switches since removed from the main code (bench_edges,
# bench_refresh: varianti/README.md). The data folders are replaced, not linked inside: at the
# tag some missions were in git, and a link inside MissionMap/ would not be found.
set -e
if [ $# -lt 2 ]; then
    echo "usage: $0 <tag or commit> <script relative to the repository> [arguments]" >&2
    exit 2
fi
REF=$1
SCRIPT=$2
shift 2
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
WT="$(mktemp -d /tmp/run_at_tag_XXXXXX)"
git -C "$REPO" worktree add --detach -q "$WT" "$REF"
trap 'git -C "$REPO" worktree remove --force "$WT"' EXIT
for d in MissionMap MissionLogs graph; do
    rm -rf -- "${WT:?}/${d:?}"
    [ -e "$REPO/$d" ] && ln -s "$REPO/$d" "$WT/$d"
done
echo "$SCRIPT on the code of $REF ($(git -C "$WT" log -1 --format='%h %ad' --date=short)) in $WT"
cd "$WT"
python3 "$SCRIPT" "$@"
