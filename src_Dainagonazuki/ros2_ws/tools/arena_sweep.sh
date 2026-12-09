#!/usr/bin/env bash
# Try Ver2 tunables against Ver1 in the arena. Each argument is one setting:
# a space-separated list of V2_* assignments, or "default".
#   bash arena_sweep.sh <seeds> "default" "V2_GK_DEPTH=0.6" "V2_SHOOT_PROB=0.2 V2_SHOT_DIST=10"
SEEDS=$1; shift
DIR=/tmp/arena_sweep
mkdir -p "${DIR}"
T="$(dirname "$0")"
for cfg in "$@"; do
  tag=$(echo "${cfg}" | tr ' =' '_-')
  echo "=== ${cfg}"
  if [ "${cfg}" = "default" ]; then
    bash "${T}/arena_eval.sh" v2 v1 "${SEEDS}" 600 "${DIR}/${tag}.jsonl" 12 | tail -10 | grep -v '^{'
  else
    env ${cfg} bash "${T}/arena_eval.sh" v2 v1 "${SEEDS}" 600 "${DIR}/${tag}.jsonl" 12 | tail -10 | grep -v '^{'
  fi
done
