#!/usr/bin/env bash
# Build everything needed for the simulation, then run sim_smoke_test.sh,
# in a window the user can watch. Log: /tmp/musashi_smoke.log
LOG=/tmp/musashi_smoke.log
D="$(dirname "$0")"
{
  bash "${D}/build_wsl.sh" --packages-up-to musashi_bringup musashi_sim_support && \
  bash "${D}/sim_smoke_test.sh" "$@"
} 2>&1 | tee "${LOG}"
echo "SMOKE_DONE exit=${PIPESTATUS[0]}" | tee -a "${LOG}"
exec bash -i
