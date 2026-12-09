"""Log what the Alpha (role 1) of each team commands near the ball: ball distance/angle
as the robot sees it, commanded speed and turn rate, and the achieved speed."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from musashi_msgs.msg import PlayerState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 40.0
names = [f'{t}/robot{i}' for t in ('blue', 'magenta') for i in range(1, 6)]
rclpy.init()
node = rclpy.create_node('probe_alpha')
st, cmd, odo = {}, {}, {}
for k in names:
    node.create_subscription(PlayerState, f'/{k}/team/state', lambda m, k=k: st.__setitem__(k, m), 10)
    node.create_subscription(Twist, f'/{k}/cmd_vel', lambda m, k=k: cmd.__setitem__(k, m), 10)
    node.create_subscription(Odometry, f'/{k}/odom', lambda m, k=k: odo.__setitem__(k, m), qos_profile_sensor_data)
end = time.time() + secs
nxt = time.time()
hist = []
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.02)
    if time.time() < nxt:
        continue
    nxt += 0.25
    for k in names:
        s = st.get(k)
        if s is None or s.role != 1 or not (0 < s.ball.distance < 1.5) or k not in cmd:
            if s is not None and s.role == 1 and len(hist) == 0 and int(time.time() * 4) % 8 == 0:
                print(f"{k} alpha ball d={s.ball.distance:.2f} have cmd={k in cmd}", flush=True)
            continue
        c = cmd[k]
        v = math.hypot(c.linear.x, c.linear.y)
        o = odo.get(k)
        va = math.hypot(o.twist.twist.linear.x, o.twist.twist.linear.y) if o else -1
        hist.append((s.ball.distance, v))
        print(f'{k:15s} ball d={s.ball.distance:4.2f} ang={math.degrees(s.ball.angle):6.1f}  '
              f'cmd v={v:4.2f} dir={math.degrees(math.atan2(c.linear.y, c.linear.x)):6.1f} w={c.angular.z:5.2f}  '
              f'odom v={va:4.2f} w={o.twist.twist.angular.z if o else 0:5.2f} have={s.haveball} state={s.state}', flush=True)
for lo, hi in ((0, 0.5), (0.5, 1.0), (1.0, 1.5)):
    vs = [v for d, v in hist if lo <= d < hi]
    if vs:
        print(f'ball {lo}-{hi} m: n={len(vs)} mean cmd v {sum(vs) / len(vs):.2f}')
