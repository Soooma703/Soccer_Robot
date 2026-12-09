"""Count /ground_truth and /clock messages for a few seconds (DDS link check)."""
import sys
import time

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

rclpy.init()
n = rclpy.create_node('probe_gt')
c = {'gt': 0, 'clock': 0, 'last': None}


def on_gt(m):
    c['gt'] += 1
    c['last'] = m


n.create_subscription(PoseArray, '/ground_truth', on_gt, qos_profile_sensor_data)
n.create_subscription(Clock, '/clock', lambda m: c.__setitem__('clock', c['clock'] + 1), 10)
end = time.time() + float(sys.argv[1] if len(sys.argv) > 1 else 6)
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
print('ground_truth msgs', c['gt'], 'clock msgs', c['clock'])
if c['last']:
    b = c['last'].poses[0].position
    print('ball', round(b.x, 2), round(b.y, 2), round(b.z, 2), 'poses', len(c['last'].poses))
