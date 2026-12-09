#!/usr/bin/env bash
# Wait for a match to start, then watch ball play for $1 seconds. Log: /tmp/musashi_match.log
D="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
source ~/musashi_ws/install/setup.bash
source "${D}/dds_env.sh"
{
  echo "waiting 35 s for the match to start..."; sleep 35
  python3 "${D}/probe_match.py" "${1:-60}" 5
  python3 "${D}/probe_speed.py" 20 5
} 2>&1 | tee /tmp/musashi_match.log
echo "MATCH_DONE" | tee -a /tmp/musashi_match.log
exec bash -i
