"""Watch a match and summarise ball play per robot.

Usage: python3 probe_match.py [seconds] [robots_per_team]
Per robot: role, behaviour state histogram, share of time the ball sensor says
"held", share of time the behaviour says haveBall, kicks sent, time within 0.5 m
of the ball, closest approach. Also writes /tmp/musashi_match.csv (0.1 s samples).
"""
import collections
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseArray
from musashi_msgs.msg import PlayerState
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Float32MultiArray

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
n = int(sys.argv[2]) if len(sys.argv) > 2 else 5
names = [f'blue/robot{i}' for i in range(1, n + 1)] + [f'magenta/robot{i}' for i in range(1, n + 1)]
rclpy.init()
node = rclpy.create_node('probe_match')
last = {'gt': None}
st = {k: None for k in names}
held = {k: False for k in names}
kicks = {k: [] for k in names}


def on_gt(m):
    last['gt'] = m


node.create_subscription(PoseArray, '/ground_truth', on_gt, qos_profile_sensor_data)
for k in names:
    node.create_subscription(PlayerState, f'/{k}/team/state', lambda m, k=k: st.__setitem__(k, m), 10)
    node.create_subscription(Range, f'/{k}/ball_sensor',
                             lambda m, k=k: held.__setitem__(k, math.isfinite(m.range)), qos_profile_sensor_data)
    node.create_subscription(Float32MultiArray, f'/{k}/kick',
                             lambda m, k=k: kicks[k].append(list(m.data)), 10)

agg = {k: collections.Counter() for k in names}
states = {k: collections.Counter() for k in names}
roles = {k: collections.Counter() for k in names}
closest = {k: 99.0 for k in names}
samples = 0
rows = []
end = time.time() + secs
next_s = time.time()
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.02)
    if time.time() < next_s or last['gt'] is None:
        continue
    next_s += 0.1
    samples += 1
    g = last['gt']
    b = g.poses[0].position
    row = [round(time.time(), 2), round(b.x, 2), round(b.y, 2), round(b.z, 2)]
    for j, k in enumerate(names):
        p = g.poses[1 + j].position
        d = math.hypot(p.x - b.x, p.y - b.y)
        closest[k] = min(closest[k], d)
        agg[k]['near'] += d < 0.5
        agg[k]['held'] += held[k]
        s = st[k]
        if s is not None:
            agg[k]['have'] += s.haveball == 1
            states[k][(s.action, s.state)] += 1
            roles[k][s.role] += 1
            agg[k]['seen'] += s.ball.distance > 0.0
            mx, my = s.moveto.position.x, s.moveto.position.y
            agg[k]['tgt_ball'] += math.hypot(mx - b.x, my - b.y) if s.ball.distance > 0.0 else 0.0
            agg[k]['tgt_me'] += math.hypot(mx - p.x, my - p.y)
        row += [round(p.x, 2), round(p.y, 2), int(held[k]), s.haveball if s else -1, s.role if s else -1,
                round(s.moveto.position.x, 2) if s else 0, round(s.moveto.position.y, 2) if s else 0]
    rows.append(row)

with open('/tmp/musashi_match.csv', 'w') as f:
    f.write('t,bx,by,bz,' + ','.join(f'{k}_x,{k}_y,{k}_held,{k}_have,{k}_role,{k}_mx,{k}_my' for k in names) + '\n')
    for r in rows:
        f.write(','.join(str(v) for v in r) + '\n')
print(f'samples {samples} (0.1 s)')
for k in names:
    s = st[k]
    pct = {a: 100.0 * agg[k][a] / max(1, samples) for a in ('near', 'held', 'have', 'seen')}
    seen = max(1, agg[k]['seen'])
    top = ', '.join(f'a{a}/s{b}:{c}' for (a, b), c in states[k].most_common(3))
    print(f'{k:16s} role={s.role if s else "?"} near<0.5m {pct["near"]:4.0f}%  sensor held {pct["held"]:4.0f}%  '
          f'roles {dict(roles[k])}  haveBall {pct["have"]:4.0f}%  sees ball {pct["seen"]:4.0f}%  '
          f'target-ball {agg[k]["tgt_ball"] / seen:4.1f} m  target-me {agg[k]["tgt_me"] / max(1, samples):4.1f} m  kicks {len(kicks[k])} {kicks[k][:3]}  closest {closest[k]:.2f} m  [{top}]')
