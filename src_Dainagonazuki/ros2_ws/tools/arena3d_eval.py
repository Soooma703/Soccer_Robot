#!/usr/bin/env python3
"""Run many 3D (MuJoCo) matches in parallel and summarise them.

  tools/arena3d_eval.py --bin build_arena/musashi_arena3d --a v2 --b v1 --seeds 8 \
      --conds clean,real --duration 300 --out /tmp/eval.jsonl [--a-env "V2_X=1"] [--keep-events dir]

Team A plays both sides (blue on even seeds, magenta on odd ones). Conditions
are the same as tools/arena_robust.py ("real" = sensor noise, dropouts, 0.1 s
perception and 0.07 s actuation latency, 4 deg kick error). The summary is from
A's point of view; "opp_touch" is the number of times B touched the ball in open
play (B's own restarts, kick-off included, are not counted: the target is 0).
"""
import argparse
import concurrent.futures as cf
import json
import os
import pathlib
import subprocess
import sys

WS = pathlib.Path(__file__).resolve().parents[1]
CONDITIONS = {
    'clean': [],
    'real': ['--noise-pos', '0.08', '--noise-ball', '0.15', '--ball-drop', '0.15',
             '--obs-delay', '3', '--cmd-delay', '2', '--kick-err', '4'],
    'delay': ['--obs-delay', '3', '--cmd-delay', '2'],
    'odelay': ['--obs-delay', '3'],
    'cdelay': ['--cmd-delay', '2'],
    'noise': ['--noise-pos', '0.08', '--noise-ball', '0.15', '--ball-drop', '0.15', '--kick-err', '4'],
}


def run(job):
    bin_, a, b, seed, cond, dur, a_env, b_env, ev_dir, extra = job
    blue_is_a = seed % 2 == 0
    cmd = [bin_, '--model', str(WS / 'sim' / 'mujoco' / 'msl_5v5.xml'),
           '--blue', a if blue_is_a else b, '--magenta', b if blue_is_a else a,
           '--duration', str(dur), '--seed', str(seed)] + CONDITIONS[cond] + extra
    if a_env:
        cmd += ['--blue-env' if blue_is_a else '--magenta-env', a_env]
    if b_env:
        cmd += ['--magenta-env' if blue_is_a else '--blue-env', b_env]
    if ev_dir:
        cmd += ['--events', f'{ev_dir}/{cond}_s{seed}.jsonl', '--trace', f'{ev_dir}/{cond}_s{seed}.csv']
    pr = subprocess.run(cmd, capture_output=True, text=True)
    if pr.returncode != 0:
        print('FAILED:', ' '.join(cmd), '\n', pr.stderr[-600:], file=sys.stderr)
        return None
    out = pr.stdout.strip().splitlines()[-1]
    r = json.loads(out)
    ia, ib = (0, 1) if blue_is_a else (1, 0)
    r.update(cond=cond, a_side='blue' if blue_is_a else 'magenta', ia=ia, ib=ib)
    return r


def summarise(rows):
    out = {}
    for cond in sorted({r['cond'] for r in rows}):
        rs = [r for r in rows if r['cond'] == cond]
        n = len(rs)

        def mean(f):
            return sum(f(r) for r in rs) / n
        out[cond] = {
            'n': n,
            'win': sum(r['goals'][r['ia']] > r['goals'][r['ib']] for r in rs),
            'draw': sum(r['goals'][r['ia']] == r['goals'][r['ib']] for r in rs),
            'gf': round(mean(lambda r: r['goals'][r['ia']]), 2),
            'ga': round(mean(lambda r: r['goals'][r['ib']]), 2),
            'opp_touch': round(mean(lambda r: r['touches'][r['ib']]), 1),
            'opp_gain': round(mean(lambda r: r['gains'][r['ib']]), 1),
            'fouls': round(mean(lambda r: r['restart_fouls'][r['ia']]), 2),
            'opp_fouls': round(mean(lambda r: r['restart_fouls'][r['ib']]), 2),
            'zero_touch_games': sum(r['touches'][r['ib']] == 0 for r in rs),
            'pass_ok%': round(100 * sum(r['passes_ok'][r['ia']] for r in rs)
                              / max(1, sum(r['passes'][r['ia']] for r in rs))),
            'pass_cut%': round(100 * sum(r['passes_cut'][r['ia']] for r in rs)
                               / max(1, sum(r['passes'][r['ia']] for r in rs))),
            'passes': round(mean(lambda r: r['passes'][r['ia']]), 1),
            'shots': round(mean(lambda r: r['shots'][r['ia']]), 1),
            'control%': round(100 * mean(lambda r: r['control'][r['ia']])),
            'outs': round(mean(lambda r: r['outs'][r['ia']]), 1),
            'hard': round(mean(lambda r: r['hard'][r['ia']]), 1),
            'opp_hard': round(mean(lambda r: r['hard'][r['ib']]), 1),
        }
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bin', default=str(WS / 'build_arena' / 'musashi_arena3d'))
    ap.add_argument('--a', default='v2')
    ap.add_argument('--b', default='v1')
    ap.add_argument('--seeds', type=int, default=8)
    ap.add_argument('--seed0', type=int, default=0)
    ap.add_argument('--conds', default='clean,real')
    ap.add_argument('--duration', type=float, default=300)
    ap.add_argument('--a-env', default='')
    ap.add_argument('--b-env', default='')
    ap.add_argument('--keep-events', default='')
    ap.add_argument('--extra', default='', help='more arena3d options, space separated')
    ap.add_argument('--jobs', type=int, default=os.cpu_count())
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    if a.keep_events:
        os.makedirs(a.keep_events, exist_ok=True)
    jobs = [(a.bin, a.a, a.b, s, c, a.duration, a.a_env, a.b_env, a.keep_events, a.extra.split())
            for c in a.conds.split(',') for s in range(a.seed0, a.seed0 + a.seeds)]
    with cf.ThreadPoolExecutor(max(1, a.jobs)) as ex:
        rows = [r for r in ex.map(run, jobs) if r is not None]
    if a.out:
        with open(a.out, 'w') as f:
            for r in rows:
                f.write(json.dumps(r) + '\n')
    print(json.dumps(summarise(rows), ensure_ascii=False, indent=1))
    sys.stdout.flush()


if __name__ == '__main__':
    main()
