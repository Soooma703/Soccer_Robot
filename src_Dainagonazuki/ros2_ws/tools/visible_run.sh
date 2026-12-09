#!/usr/bin/env bash
# Run a command in a terminal the user can watch, log it, mark the end.
# usage: bash visible_run.sh <log> <command...>
LOG=$1; shift
source /opt/ros/humble/setup.bash
[ -f "${HOME}/musashi_ws/install/setup.bash" ] && source "${HOME}/musashi_ws/install/setup.bash"
( "$@" ) 2>&1 | tee "${LOG}"
echo "VISIBLE_RUN_DONE exit=${PIPESTATUS[0]}" | tee -a "${LOG}"
exec bash -i
