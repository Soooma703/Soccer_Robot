"""Referee and scorekeeper for one Isaac Sim match (WSL side).

Starts the match (STOP, KICKOFF for the first team, START), restarts after each
goal like auto_referee.py, and stops after the given simulated seconds, printing
the score and writing one JSON line to /tmp/isaac_match.jsonl.

  python3 isaac_match.py <sim_seconds> <label> [first_kickoff_team]
(source the workspace and dds_env.sh first; isaac_5v5.py and the behaviour
nodes must be running)
"""
import json
import sys
import threading
import time

import rclpy
from musashi_msgs.msg import RefereeCmd
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
LABEL = sys.argv[2] if len(sys.argv) > 2 else 'match'
FIRST = sys.argv[3] if len(sys.argv) > 3 else 'blue'
TEAMS = ('blue', 'magenta')
rclpy.init()
node = rclpy.create_node('isaac_match')
pubs = {t: node.create_publisher(RefereeCmd, f'/{t}/referee', 10) for t in TEAMS}
state = {'clock': None, 'start': None, 'score': {'blue': 0, 'magenta': 0}, 'goals': []}


def send(command, target):
    for t in TEAMS:
        pubs[t].publish(RefereeCmd(command=command, target_team=target))
    print(f'referee: {command} {target}', flush=True)


def kickoff(team):
    send('STOP', '')
    time.sleep(2.0)
    send('KICKOFF', team)
    time.sleep(4.0)
    send('START', team)


def on_clock(m):
    state['clock'] = m.clock.sec + m.clock.nanosec * 1e-9


def on_event(msg):
    parts = msg.data.split()
    if parts and parts[0] == 'GOAL' and len(parts) >= 2:
        scorer = parts[1]
        state['score'][scorer] += 1
        t = (state['clock'] or 0.0) - (state['start'] or 0.0)
        state['goals'].append([round(t, 1), scorer])
        print(f'GOAL {scorer} at {t:.0f} s  blue {state["score"]["blue"]} - '
              f'magenta {state["score"]["magenta"]}', flush=True)
        conceded = 'magenta' if scorer == 'blue' else 'blue'
        threading.Thread(target=kickoff, args=(conceded,), daemon=True).start()


node.create_subscription(Clock, '/clock', on_clock, 10)
node.create_subscription(String, '/sim/event', on_event, 10)
spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
spin.start()
print('waiting for /clock ...', flush=True)
while state['clock'] is None:
    time.sleep(0.5)
time.sleep(3.0)
for _ in range(3):   # make sure late subscribers hear it
    send('STOP', '')
    time.sleep(0.3)
state['start'] = state['clock']
kickoff(FIRST)
w0 = time.time()
while (state['clock'] - state['start']) < DUR:
    time.sleep(1.0)
    el = state['clock'] - state['start']
    if int(el) % 30 == 0:
        print(f'  sim {el:.0f} s / {DUR:.0f} (real {time.time() - w0:.0f} s)', flush=True)
send('STOP', '')
res = {'label': LABEL, 'sim_seconds': DUR, 'score': state['score'], 'goals': state['goals'],
       'real_seconds': round(time.time() - w0)}
print('RESULT', json.dumps(res), flush=True)
with open('/tmp/isaac_match.jsonl', 'a') as f:
    f.write(json.dumps(res) + '\n')
