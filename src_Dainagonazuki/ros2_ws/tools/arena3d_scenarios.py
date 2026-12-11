#!/usr/bin/env python3
"""Play the comparison scenarios (sim/scenarios/*.txt) in the MuJoCo 3D arena,
or compare MuJoCo and Isaac logs of the same scenarios.

  tools/arena3d_scenarios.py [--bin build_arena/musashi_arena3d] [--only kick_p3,...]
  tools/arena3d_scenarios.py --compare logs/scenarios     (needs <name>_mujoco.csv and <name>_isaac.csv)

Both sims write the same CSV columns (musashi_arena3d --trace and sim/isaac/run_scenario.py).
"""
import argparse
import csv
import json
import math
import pathlib
import subprocess

WS = pathlib.Path(__file__).resolve().parents[1]
SCEN = WS / 'sim' / 'scenarios'


def load(path):
    rows = list(csv.DictReader(open(path)))
    return [{k: float(v) for k, v in r.items()} for r in rows]


def metrics(name, rows):
    """A few numbers per scenario that say whether two sims agree."""
    t = [r['t'] for r in rows]

    def at(tt):
        return min(rows, key=lambda r: abs(r['t'] - tt))

    def bspeed(i):
        if i <= 0 or i >= len(rows):
            return 0.0
        a, b = rows[i - 1], rows[i]
        return math.hypot(b['bx'] - a['bx'], b['by'] - a['by']) / max(1e-6, b['t'] - a['t'])

    out = {}
    kick_t = None
    for i in range(1, len(rows)):
        if rows[i - 1]['held'] >= 0 and rows[i]['held'] < 0 and bspeed(i + 1) > 0.5:
            kick_t = rows[i]['t']
            break
    if kick_t is not None:
        idx = {r['t']: k for k, r in enumerate(rows)}

        def v_at(dt):
            return round(bspeed(idx[at(kick_t + dt)['t']]), 2)
        out['kick_t'] = round(kick_t, 2)
        out['v+0.1s'] = v_at(0.1)
        out['v+0.5s'] = v_at(0.5)
        out['v+1.5s'] = v_at(1.5)
        out['decel_0.5_1.5'] = round(out['v+0.5s'] - out['v+1.5s'], 2)
        out['roll_dist_3s'] = round(math.hypot(at(kick_t + 3)['bx'] - at(kick_t)['bx'],
                                               at(kick_t + 3)['by'] - at(kick_t)['by']), 2)
    out['max_ball_z'] = round(max(r['bz'] for r in rows), 2)
    out['held_end'] = int(rows[-1]['held'])
    held_frac = sum(r['held'] >= 0 for r in rows) / len(rows)
    out['held_frac'] = round(held_frac, 2)
    sp = [math.hypot(rows[i]['b1_x'] - rows[i - 1]['b1_x'], rows[i]['b1_y'] - rows[i - 1]['b1_y'])
          / max(1e-6, t[i] - t[i - 1]) for i in range(1, len(rows))]
    out['b1_vmax'] = round(max(sp), 2) if sp else 0.0
    out['b1_end'] = [round(rows[-1]['b1_x'], 2), round(rows[-1]['b1_y'], 2)]
    out['m1_end'] = [round(rows[-1]['m1_x'], 2), round(rows[-1]['m1_y'], 2)]
    out['ball_end'] = [round(rows[-1]['bx'], 2), round(rows[-1]['by'], 2), round(rows[-1]['bz'], 2)]
    if name == 'ball_hits_robot':
        vs = [bspeed(i) for i in range(1, len(rows))]
        bxs = [r['bx'] for r in rows]
        k = max(range(len(bxs)), key=lambda i: bxs[i])
        out['bounce_back_speed'] = round(vs[min(len(vs) - 1, k + 3)], 2)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bin', default=str(WS / 'build_arena' / 'musashi_arena3d'))
    ap.add_argument('--only', default='')
    ap.add_argument('--logs', default=str(WS / 'logs' / 'scenarios'))
    ap.add_argument('--compare', default='')
    a = ap.parse_args()
    names = sorted(p.stem for p in SCEN.glob('*.txt'))
    if a.only:
        names = [n for n in names if n in a.only.split(',')]
    if a.compare:
        d = pathlib.Path(a.compare)
        for n in names:
            mj, ia = d / f'{n}_mujoco.csv', d / f'{n}_isaac.csv'
            if mj.exists() and ia.exists():
                m1, m2 = metrics(n, load(mj)), metrics(n, load(ia))
                print(n)
                for k in m1:
                    print(f'  {k:16s} mujoco {m1[k]!s:20s} isaac {m2.get(k)!s}')
        return
    logs = pathlib.Path(a.logs)
    logs.mkdir(parents=True, exist_ok=True)
    for n in names:
        out = logs / f'{n}_mujoco.csv'
        subprocess.run([a.bin, '--model', str(WS / 'sim' / 'mujoco' / 'msl_5v5.xml'), '--script',
                        str(SCEN / f'{n}.txt'), '--trace', str(out), '--trace-dt', '0.0333'],
                       check=True, capture_output=True)
        print(f'{n:16s}', json.dumps(metrics(n, load(out))))


if __name__ == '__main__':
    main()
