"""Record robot speeds during a match: achieved (from /ground_truth) and commanded (cmd_vel).

Usage: python3 probe_speed.py [seconds] [robots_per_team]
Prints the real-time factor (sim clock vs wall clock), the ground-truth rate, and per
robot the mean / 95th percentile / max of achieved and commanded speed.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseArray, Twist
from rclpy.qos import qos_profile_sensor_data

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
n = int(sys.argv[2]) if len(sys.argv) > 2 else 5
names = [f'blue/robot{i}' for i in range(1, n + 1)] + [f'magenta/robot{i}' for i in range(1, n + 1)]
rclpy.init()
node = rclpy.create_node('probe_speed')
gt = []          # (sim t, [(x, y) per robot])
cmd = {k: [] for k in names}


def on_gt(m):
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    gt.append((t, time.time(), [(p.position.x, p.position.y) for p in m.poses[1:]]))


def make_cb(k):
    return lambda m: cmd[k].append((math.hypot(m.linear.x, m.linear.y), abs(m.angular.z)))


node.create_subscription(PoseArray, '/ground_truth', on_gt, qos_profile_sensor_data)
for k in names:
    node.create_subscription(Twist, f'/{k}/cmd_vel', make_cb(k), 10)
end = time.time() + secs
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.05)

if len(gt) < 10:
    print('too few ground truth messages', len(gt))
    sys.exit(1)
sim_span = gt[-1][0] - gt[0][0]
wall_span = gt[-1][1] - gt[0][1]
print(f'ground truth msgs {len(gt)} over {wall_span:.1f} s wall = {len(gt) / wall_span:.1f}/s; '
      f'sim {sim_span:.1f} s -> real-time factor {sim_span / wall_span:.2f}')


def stats(v):
    v = sorted(v)
    if not v:
        return 'n/a'
    return f'mean {sum(v) / len(v):.2f}  p95 {v[int(0.95 * (len(v) - 1))]:.2f}  max {v[-1]:.2f}'


all_sp, all_cmd = [], []
for j, k in enumerate(names):
    sp = []
    for a in range(0, len(gt) - 4, 4):     # ~0.1 s windows
        b = a + 4
        dt = gt[b][0] - gt[a][0]
        if dt <= 0:
            continue
        (x0, y0), (x1, y1) = gt[a][2][j], gt[b][2][j]
        sp.append(math.hypot(x1 - x0, y1 - y0) / dt)
    cv = [c[0] for c in cmd[k]]
    all_sp += sp
    all_cmd += cv
    print(f'{k:16s} achieved {stats(sp)} | commanded {stats(cv)}')
print(f'{"all":16s} achieved {stats(all_sp)} | commanded {stats(all_cmd)}')
moving = [s for s in all_sp if s > 0.1]
print(f'share of time moving (>0.1 m/s): {100.0 * len(moving) / max(1, len(all_sp)):.0f}%, '
      f'at >=1.5 m/s: {100.0 * sum(s >= 1.5 for s in all_sp) / max(1, len(all_sp)):.0f}%')
