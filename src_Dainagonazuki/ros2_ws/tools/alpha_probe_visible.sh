#!/usr/bin/env bash
D="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash; source ~/musashi_ws/install/setup.bash; source "${D}/dds_env.sh"
{ echo "waiting 40 s for the match..."; sleep 40; python3 "${D}/probe_alpha.py" 40; } 2>&1 | tee /tmp/musashi_alpha.log
echo ALPHA_DONE | tee -a /tmp/musashi_alpha.log
exec bash -i
