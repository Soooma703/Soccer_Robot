"""Referee for simulated matches: after a goal, restart with a kick-off.

Listens to /sim/event ('GOAL <scoring team> <blue> <magenta>', from isaac_5v5.py, which
already put the robots and the ball back to the kick-off positions) and sends to both
teams: STOP, then after 2 s KICKOFF for the team that conceded, then after 4 s START.
Usage (WSL, after sourcing the workspace and dds_env.sh): python3 auto_referee.py
"""
import threading
import time

import rclpy
from musashi_msgs.msg import RefereeCmd
from std_msgs.msg import String

TEAMS = ('blue', 'magenta')
rclpy.init()
node = rclpy.create_node('auto_referee')
pubs = {t: node.create_publisher(RefereeCmd, f'/{t}/referee', 10) for t in TEAMS}


def send(command, target):
    for t in TEAMS:
        pubs[t].publish(RefereeCmd(command=command, target_team=target))
    print(f'referee: {command} {target}', flush=True)


def restart(scorer):
    conceded = 'magenta' if scorer == 'blue' else 'blue'
    send('STOP', '')
    time.sleep(2.0)
    send('KICKOFF', conceded)
    time.sleep(4.0)
    send('START', conceded)


def on_event(msg):
    parts = msg.data.split()
    if parts and parts[0] == 'GOAL' and len(parts) >= 2:
        print(f'GOAL for {parts[1]}  score blue {parts[2] if len(parts) > 2 else "?"} - '
              f'magenta {parts[3] if len(parts) > 3 else "?"}', flush=True)
        threading.Thread(target=restart, args=(parts[1],), daemon=True).start()


node.create_subscription(String, '/sim/event', on_event, 10)
print('auto_referee: waiting for goals on /sim/event', flush=True)
rclpy.spin(node)
