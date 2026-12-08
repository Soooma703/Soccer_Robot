#!/usr/bin/env bash
# Run build_wsl.sh in a terminal the user can watch, keep a log for later
# inspection (/tmp/musashi_build.log), then leave an interactive shell open.
LOG=/tmp/musashi_build.log
bash "$(dirname "$0")/build_wsl.sh" "$@" 2>&1 | tee "${LOG}"
echo "BUILD_SCRIPT_DONE exit=${PIPESTATUS[0]}" | tee -a "${LOG}"
exec bash -i
