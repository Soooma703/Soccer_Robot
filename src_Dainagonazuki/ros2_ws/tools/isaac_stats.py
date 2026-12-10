"""Watch an Isaac Sim match and measure what the tactics actually get done (WSL side).

Reads /ground_truth (ball, blue 1..5, magenta 1..5) and every robot's kick request,
and works out, per team:
  - kick requests, and how many became a kick (the sim only kicks a held ball)
  - kicks, their measured speed against the requested power
  - passes: a kick that is not a shot, ending when a robot next holds the ball
    (same team = completed, other team = lost), plus how often a pass came
    within reach of a team mate who then failed to hold it
  - holds, time held, and holds lost without a kick (taken off the robot)
  - free-rolling ball deceleration
so the headless arena can be compared with, and calibrated to, the 3D sim.

  python3 isaac_stats.py <sim_seconds> <label>
Prints STATS {json} at the end and appends it to /tmp/isaac_stats.jsonl.
"""
import json
import math
import sys

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray, String

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
LABEL = sys.argv[2] if len(sys.argv) > 2 else 'match'
N = 5
TEAMS = ('blue', 'magenta')
L = 22.0
GW = 2.4
HOLD_DIST = 0.285
HELD_TOL = 0.13         # ball centre within this of the mouth point = held
TOUCH = 0.26 + 0.11 + 0.04   # robot radius + ball radius + margin: the robot touches the ball
REACH = 0.6             # a pass "reached" a team mate when it came this close to it

rclpy.init()
node = rclpy.create_node('isaac_stats')
# full trace at 10 Hz plus one line per event, for looking at individual plays afterwards
trace = open(f'/tmp/isaac_trace_{LABEL}.jsonl', 'w')
NL = chr(10)


def log_event(**kw):
    trace.write(json.dumps({'ev': kw}) + NL)


def new_team():
    return {'kick_fired': 0, 'kick_ignored': 0, 'kick_req': 0, 'kicks': 0, 'shots': 0, 'passes': 0,
            'pass_ok': 0, 'pass_lost': 0, 'pass_none': 0, 'pass_reached_mate': 0,
            'pass_reached_not_held': 0, 'holds': 0, 'held_s': 0.0, 'taken': 0,
            'touches': 0, 'touch_s': 0.0, 'kick_speed_per_power': [], 'pass_len': []}


S = {t: new_team() for t in TEAMS}
st = {'t0': None, 't': None, 'prev': None, 'owner': None, 'owner_since': None,
      'kick_pending': None, 'flight': None, 'decel': [], 'goals': 0, 'touching': [False] * (2 * N)}


def team_of(i):
    return TEAMS[i // N]


def make_kick_cb(i):
    def cb(msg):
        if st['t0'] is None or len(msg.data) < 1 or msg.data[0] <= 0:
            return
        S[team_of(i)]['kick_req'] += 1
    return cb


for k in range(2 * N):
    node.create_subscription(Float32MultiArray, f'/{team_of(k)}/robot{k % N + 1}/kick',
                             make_kick_cb(k), 50)


def on_event(msg):
    p = msg.data.split()
    if st['t0'] is not None and p and p[0] in ('KICK', 'KICK_IGNORED') and len(p) >= 3:
        team, rid = p[1], int(p[2])
        S[team]['kick_fired' if p[0] == 'KICK' else 'kick_ignored'] += 1
        if p[0] == 'KICK' and st['prev'] is not None:
            end_flight(None, 'kicked_again')
            _, bx, by, _, rob = st['prev']
            st['kick_pending'] = {'k': TEAMS.index(team) * N + rid - 1, 'power': float(p[3]),
                                  't': st['t'], 'bx': bx, 'by': by, 'rob': rob}
        if p[0] == 'KICK_IGNORED' and st['prev'] is not None:
            _, bx, by, bz, rob = st['prev']
            x, y, yaw = rob[TEAMS.index(team) * N + rid - 1]
            c, s_ = math.cos(yaw), math.sin(yaw)
            lx, ly = c * (bx - x) + s_ * (by - y), -s_ * (bx - x) + c * (by - y)
            log_event(type='kick_ignored', t=round(st['t'] - st['t0'], 2), team=team, rid=rid,
                      ball_local=[round(lx, 2), round(ly, 2), round(bz, 2)])
    if msg.data.startswith('GOAL'):
        st['goals'] += 1
        end_flight(None, 'goal')


node.create_subscription(String, '/sim/event', on_event, 10)


def end_flight(holder, why):
    f = st['flight']
    if f is None:
        return
    st['flight'] = None
    log_event(type='flight_end', t=round(st['t'] - st['t0'], 2), team=f['team'], kicker=f['kicker'],
              shot=f['shot'], holder=holder, why=why, reached=f['reached'])
    T = S[f['team']]
    if f['shot']:
        return
    if holder is None:
        T['pass_none'] += 1
    elif team_of(holder) == f['team']:
        T['pass_ok'] += 1
    else:
        T['pass_lost'] += 1
    if f['reached']:
        T['pass_reached_mate'] += 1
        if holder is None or team_of(holder) != f['team']:
            T['pass_reached_not_held'] += 1


def on_gt(msg):
    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    if len(msg.poses) < 1 + 2 * N:
        return
    if st['t0'] is None:
        st['t0'] = t
    st['t'] = t
    b = msg.poses[0].position
    rob = []
    for k in range(2 * N):
        p = msg.poses[1 + k]
        yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
        rob.append((p.position.x, p.position.y, yaw))
    prev = st['prev']
    st['prev'] = (t, b.x, b.y, b.z, rob)
    if t - st.get('last_trace', -1.0) >= 0.1:
        st['last_trace'] = t
        trace.write(json.dumps({'t': round(t - st['t0'], 2), 'b': [round(b.x, 2), round(b.y, 2), round(b.z, 2)],
                                'r': [[round(x, 2), round(y, 2), round(a, 2)] for x, y, a in rob]}) + NL)
    if prev is None or t - prev[0] <= 1e-4:
        return
    dt = t - prev[0]
    vx, vy = (b.x - prev[1]) / dt, (b.y - prev[2]) / dt
    speed = math.hypot(vx, vy)
    # a jump back to the centre spot is a restart, not motion
    if math.hypot(b.x - prev[1], b.y - prev[2]) > 1.5:
        end_flight(None, 'reset')
        st['owner'] = None
        return

    # touches: a robot coming into contact with the ball (rising edge), and time in contact
    for k, (x, y, _) in enumerate(rob):
        tch = math.hypot(b.x - x, b.y - y) < TOUCH and b.z < 0.4
        if tch and not st['touching'][k]:
            S[team_of(k)]['touches'] += 1
        if tch:
            S[team_of(k)]['touch_s'] += dt
        st['touching'][k] = tch

    # who holds the ball now
    holder = None
    for k, (x, y, yaw) in enumerate(rob):
        mx, my = x + HOLD_DIST * math.cos(yaw), y + HOLD_DIST * math.sin(yaw)
        if math.hypot(b.x - mx, b.y - my) < HELD_TOL and b.z < 0.25:
            holder = k
    owner = st['owner']
    if holder != owner:
        if owner is not None:
            S[team_of(owner)]['held_s'] += t - st['owner_since']
        if holder is not None:
            S[team_of(holder)]['holds'] += 1
            end_flight(holder, 'held')
            # taken off the previous holder without a kick
            if owner is not None and team_of(owner) != team_of(holder) and st['flight'] is None:
                S[team_of(owner)]['taken'] += 1
                log_event(type='taken', t=round(t - st['t0'], 2), lost_by=owner, by=holder,
                          held_for=round(t - st['owner_since'], 2))
        st['owner'], st['owner_since'] = holder, t

    # a kick, as reported by the sim (KICK event); its direction and speed are taken
    # from the ball 0.1 s later
    pv = st.get('pv', 0.0)
    st['pv'] = speed
    kp = st.get('kick_pending')
    if kp is not None and st['t'] - kp['t'] >= 0.1:
        st['kick_pending'] = None
        kicker, power = kp['k'], kp['power']
        el = st['t'] - kp['t']
        kvx, kvy = (b.x - kp['bx']) / el, (b.y - kp['by']) / el
        ks = math.hypot(kvx, kvy)
        team = team_of(kicker)
        T = S[team]
        T['kicks'] += 1
        T['kick_speed_per_power'].append(round(ks / power, 2))
        gx = L / 2.0 if team == 'blue' else -L / 2.0
        shot = False
        if (gx - kp['bx']) * kvx > 0:
            tt = (gx - kp['bx']) / kvx
            shot = abs(kp['by'] + kvy * tt) < GW / 2.0 + 0.5
        if shot:
            T['shots'] += 1
        else:
            T['passes'] += 1
        opp = [k for k in range(2 * N) if team_of(k) != team]
        pressure = min(math.hypot(kp['rob'][k][0] - kp['bx'], kp['rob'][k][1] - kp['by']) for k in opp)
        mates = [[round(kp['rob'][k][0], 1), round(kp['rob'][k][1], 1)] for k in range(2 * N)
                 if team_of(k) == team and k != kicker]
        opps_p = [[round(kp['rob'][k][0], 1), round(kp['rob'][k][1], 1)] for k in opp]
        log_event(type='kick', t=round(kp['t'] - st['t0'], 2), kicker=kicker, team=team, shot=shot,
                  speed=round(ks, 2), power=power, x=round(kp['bx'], 2), y=round(kp['by'], 2),
                  dir=round(math.atan2(kvy, kvx), 2), nearest_opp=round(pressure, 2), mates=mates, opps=opps_p)
        st['flight'] = {'t': kp['t'], 'team': team, 'kicker': kicker, 'shot': shot,
                        'x0': kp['bx'], 'y0': kp['by'], 'reached': False}
    f = st['flight']
    if f is not None:
        for k, (x, y, _) in enumerate(rob):
            if k != f['kicker'] and team_of(k) == f['team'] and math.hypot(b.x - x, b.y - y) < REACH:
                f['reached'] = True
        if t - f['t'] > 6.0:
            end_flight(None, 'timeout')
        elif holder is not None:
            pass
        if not f['shot'] and st['flight'] is None:
            S[f['team']]['pass_len'].append(round(math.hypot(b.x - f['x0'], b.y - f['y0']), 1))
    # free rolling deceleration (no robot near, on the ground)
    near = min(math.hypot(b.x - x, b.y - y) for x, y, _ in rob)
    if near > 0.8 and b.z < 0.15 and 0.3 < speed < 8.0 and 0.0 < pv - speed < 0.5:
        st['decel'].append((pv - speed) / dt)


node.create_subscription(PoseArray, '/ground_truth', on_gt, qos_profile_sensor_data)

last_print = 0.0
while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.5)
    if st['t0'] is not None:
        el = st['t'] - st['t0']
        if el - last_print >= 60.0:
            last_print = el
            print(f'stats: sim {el:.0f} s', flush=True)
        if el >= DUR:
            break


def med(a):
    a = sorted(a)
    return a[len(a) // 2] if a else None


out = {'label': LABEL, 'sim_seconds': DUR}
for team in TEAMS:
    T = S[team]
    r = {k: v for k, v in T.items() if not isinstance(v, list)}
    r['held_s'] = round(r['held_s'], 1)
    r['touch_s'] = round(r['touch_s'], 1)
    r['pass_ok_rate'] = round(T['pass_ok'] / T['passes'], 2) if T['passes'] else None
    r['kick_speed_per_power_median'] = med(T['kick_speed_per_power'])
    r['pass_len_median'] = med(T['pass_len'])
    out[team] = r
out['ball_decel_median'] = round(med(st['decel']), 2) if st['decel'] else None
out['ball_decel_samples'] = len(st['decel'])
print('STATS ' + json.dumps(out), flush=True)
trace.close()
with open('/tmp/isaac_stats.jsonl', 'a') as fh:
    fh.write(json.dumps(out) + '\n')
