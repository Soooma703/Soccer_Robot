#!/usr/bin/env bash
# Run Ver-A vs Ver-B matches in the headless arena, both colours each seed, in
# parallel, then print the summary. Results: one JSON line per match.
#
# usage: bash arena_eval.sh <A> <B> <seeds> <duration_s> <out.jsonl> [jobs]
#   bash arena_eval.sh v2 v1 10 600 /tmp/v2_vs_v1.jsonl 6
set -o pipefail
A=${1:-v2}; B=${2:-v1}; SEEDS=${3:-10}; DUR=${4:-600}; OUT=${5:-/tmp/arena.jsonl}; JOBS=${6:-6}
source /opt/ros/humble/setup.bash
source "${HOME}/musashi_ws/install/setup.bash"
ARENA="$(ros2 pkg prefix musashi_behavior)/lib/musashi_behavior/musashi_arena"
: > "${OUT}"
echo "arena: ${A} vs ${B}, ${SEEDS} seeds x 2 colours, ${DUR} s each, ${JOBS} at a time -> ${OUT}"
start=$(date +%s)
for s in $(seq 1 "${SEEDS}"); do
  echo "--blue ${A} --magenta ${B} --seed ${s} --duration ${DUR}"
  echo "--blue ${B} --magenta ${A} --seed ${s} --duration ${DUR}"
done | xargs -P "${JOBS}" -I{} sh -c "${ARENA} {} | tee -a ${OUT}"
echo "elapsed $(( $(date +%s) - start )) s"
python3 "$(dirname "$0")/arena_summary.py" "${OUT}" "${A}" "${B}"
