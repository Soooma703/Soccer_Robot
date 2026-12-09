#!/usr/bin/env bash
# Wait for a match to start, then record speeds for $1 seconds. Log: /tmp/musashi_speed.log
D="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
source "${D}/dds_env.sh"
{
  echo "waiting 35 s for the match to start..."; sleep 35
  python3 "${D}/probe_speed.py" "${1:-40}" 5
} 2>&1 | tee /tmp/musashi_speed.log
echo "SPEED_DONE" | tee -a /tmp/musashi_speed.log
exec bash -i
