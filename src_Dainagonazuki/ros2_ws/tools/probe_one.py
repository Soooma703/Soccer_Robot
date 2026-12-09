"""Record one robot's state, command and odometry at full rate (few topics, so nothing queues).
usage: probe_one.py <team/robotN> <seconds>"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from musashi_msgs.msg import PlayerState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

k = sys.argv[1] if len(sys.argv) > 1 else 'blue/robot2'
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0
rclpy.init()
node = rclpy.create_node('probe_one')
last = {}
node.create_subscription(PlayerState, f'/{k}/team/state', lambda m: last.__setitem__('s', m), 10)
node.create_subscription(Odometry, f'/{k}/odom', lambda m: last.__setitem__('o', m), qos_profile_sensor_data)


def on_cmd(c):
    s, o = last.get('s'), last.get('o')
    if s is None or o is None:
        return
    t = o.twist.twist
    print(f'{time.time() % 1000:8.3f} role={s.role} act={s.action} st={s.state} ball d={s.ball.distance:5.2f} '
          f'ang={math.degrees(s.ball.angle):7.1f} | cmd v={math.hypot(c.linear.x, c.linear.y):4.2f} '
          f'dir={math.degrees(math.atan2(c.linear.y, c.linear.x)):7.1f} w={c.angular.z:5.2f} | '
          f'odom v={math.hypot(t.linear.x, t.linear.y):4.2f} w={t.angular.z:5.2f} have={s.haveball}', flush=True)


node.create_subscription(Twist, f'/{k}/cmd_vel', on_cmd, 10)
end = time.time() + secs
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.05)
