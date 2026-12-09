#!/usr/bin/env bash
# End-to-end check without Isaac Sim: 2 teams x N robots + mock_sim.
# Starts the launch, gives the kick-off to blue, starts the game, and reports
# how the ball and the robots moved.  usage: bash sim_smoke_test.sh [N] [seconds] [mock_sim true|false]
# With mock_sim false, the simulator (Isaac Sim on Windows, isaac_5v5.py) must already be running.
N="${1:-5}"
SECS="${2:-30}"
MOCK="${3:-true}"
source /opt/ros/humble/setup.bash
source ~/musashi_ws/install/setup.bash
# WSL mirrored networking: multicast discovery does not work, use localhost peers (also for mock_sim)
source "$(dirname "$0")/dds_env.sh"
LOG=/tmp/musashi_sim_launch.log

ros2 launch musashi_bringup sim_two_teams.launch.py mock_sim:="${MOCK}" robots_per_team:="${N}" \
  > "${LOG}" 2>&1 &
LAUNCH_PID=$!
REF_PID=""
if [ "${MOCK}" = "false" ]; then   # Isaac Sim reports goals; restart with a kick-off
  python3 "$(dirname "$0")/auto_referee.py" > /tmp/musashi_referee.log 2>&1 &
  REF_PID=$!
fi
trap 'kill ${REF_PID} 2>/dev/null; kill -INT ${LAUNCH_PID} 2>/dev/null; wait ${LAUNCH_PID} 2>/dev/null' EXIT
sleep 8

ref() {  # team command target
  ros2 topic pub -t 3 -r 2 -w "${N}" "/$1/referee" musashi_msgs/msg/RefereeCmd \
    "{command: '$2', target_team: '$3'}" > /dev/null
}
echo "== kick-off for blue"
ref blue KICKOFF blue; ref magenta KICKOFF blue
sleep 4
echo "== start"
ref blue START blue; ref magenta START blue

python3 - "${SECS}" <<'PY'
import math, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseArray, Twist
from musashi_msgs.msg import PlayerState
rclpy.init()
n = rclpy.create_node('smoke_probe')
gt, roles, moving = [], {}, set()
n.create_subscription(PoseArray, '/ground_truth', lambda m: gt.append(m), qos_profile_sensor_data)
for team in ('blue', 'magenta'):
    for rid in range(1, 6):
        ns = f'/{team}/robot{rid}'
        n.create_subscription(PlayerState, f'{ns}/team/state',
            lambda m, k=ns: roles.__setitem__(k, (m.role, m.action, m.haveball)), 10)
        n.create_subscription(Twist, f'{ns}/cmd_vel',
            lambda m, k=ns: moving.add(k) if math.hypot(m.linear.x, m.linear.y) > 0.05 else None, 10)
end = time.time() + float(sys.argv[1])
start_ball = None
max_travel = 0.0
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
    if gt:
        b = gt[-1].poses[0].position
        if start_ball is None:
            start_ball = (b.x, b.y)
        max_travel = max(max_travel, math.hypot(b.x - start_ball[0], b.y - start_ball[1]))
b = gt[-1].poses[0].position if gt else None
print(f'robots reporting team/state: {len(roles)}')
print(f'robots that drove (|v| > 0.05): {len(moving)}')
for k in sorted(roles):
    print(f'  {k}: role={roles[k][0]} action={roles[k][1]} haveball={roles[k][2]}')
zs = [m.poses[0].position.z for m in gt]
print(f'ground truth messages: {len(gt)}, ball max height: {max(zs) if zs else 0:.2f} m')
print(f'ball max travel from start: {max_travel:.2f} m, now at ({b.x:.2f}, {b.y:.2f})' if b else 'no ground truth')
PY
echo "== errors in launch log:"
grep -iE 'error|exception|died' "${LOG}" | head -20 || true
