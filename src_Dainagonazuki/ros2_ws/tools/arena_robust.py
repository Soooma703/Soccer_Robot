#!/usr/bin/env python3
"""Robustness and play-quality matrix for one strategy in the headless arena.

Runs a candidate (strategy + V2_* settings) against several opponent styles,
in a clean world and in a "real robot" world (sensor noise, ball dropouts,
latency, kick scatter), both colours per seed, and prints one row per cell.

  python3 arena_robust.py --cand v2 --cand-env "V2_PASS_BIAS=0.2" --seeds 10 \
      --out /tmp/robust_x.jsonl [--opps v1,human,passer] [--conds clean,real]

Columns: win% (draws half), goal difference per match with 95% CI, goals for and
against, shots for/against, passes and completion, spells of 3+ passes,
contacts and hard contacts caused per match, goals from beyond 7 m.
"""
import argparse
import json
import math
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor

ARENA = os.path.expanduser(
    "~/musashi_ws/install/musashi_behavior/lib/musashi_behavior/musashi_arena")

# opponent name -> (strategy, env, human-likeness)
OPPONENTS = {
    "v1": ("v1", "", 0.0),
    "human": ("v1", "", 0.7),            # Ver1 played sloppily and unpredictably
    "passer": ("v2", "V2_DECIDE=0 V2_PASS_BIAS=0.4 V2_SHOOT_PROB=0.25", 0.0),
    "defend": ("v2", "V2_DECIDE=0 V2_REST_DEF=5.0 V2_SHOT_MAX=7 V2_BLOCK_MIN=1.5 V2_BLOCK_MAX=2.5", 0.0),
    "longshot": ("v2", "V2_DECIDE=0 V2_SHOOT_PROB=0.08 V2_SHOT_DIST=16 V2_SHOT_MAX=20 V2_KEEPER_SPEED=0", 0.0),
}
CONDITIONS = {
    "clean": [],
    "real": ["--noise-pos", "0.08", "--noise-ball", "0.15", "--ball-drop", "0.15",
             "--obs-delay", "3", "--cmd-delay", "2", "--kick-err", "4"],
    # single factors of "real", to find which one hurts
    "pos": ["--noise-pos", "0.08"],
    "ball": ["--noise-ball", "0.15"],
    "drop": ["--ball-drop", "0.15"],
    "delay": ["--obs-delay", "3", "--cmd-delay", "2"],
    "odelay": ["--obs-delay", "3"],
    "cdelay": ["--cmd-delay", "2"],
    "kick": ["--kick-err", "4"],
}


def run_one(args):
    cmd, = args
    out = subprocess.run(cmd, capture_output=True, text=True, check=False).stdout
    for line in out.splitlines():
        if line.startswith("{"):
            return json.loads(line)
    return None


def side_args(colour, strat, env, human):
    a = ["--" + colour, strat]
    if env:
        a += ["--" + colour + "-env", env]
    if human > 0:
        a += ["--" + colour + "-human", str(human)]
    return a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cand", default="v2")
    ap.add_argument("--cand-env", default="")
    ap.add_argument("--cand-human", type=float, default=0.0)
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--duration", type=float, default=600)
    ap.add_argument("--opps", default=",".join(OPPONENTS))
    ap.add_argument("--conds", default="clean,real")
    ap.add_argument("--jobs", type=int, default=12)
    ap.add_argument("--out", default="/tmp/robust.jsonl")
    ap.add_argument("--label", default="")
    a = ap.parse_args()

    jobs = []
    for cond in a.conds.split(","):
        for opp in a.opps.split(","):
            os_, oe, oh = OPPONENTS[opp]
            for seed in range(1, a.seeds + 1):
                for cand_blue in (True, False):
                    c_col, o_col = ("blue", "magenta") if cand_blue else ("magenta", "blue")
                    cmd = [ARENA, "--seed", str(seed), "--duration", str(a.duration)]
                    cmd += side_args(c_col, a.cand, a.cand_env, a.cand_human)
                    cmd += side_args(o_col, os_, oe, oh)
                    cmd += CONDITIONS[cond]
                    jobs.append(((cond, opp, 0 if cand_blue else 1), cmd))
    with ThreadPoolExecutor(a.jobs) as ex:
        results = list(ex.map(run_one, [(c,) for _, c in jobs]))

    rows = {}
    with open(a.out, "w") as f:
        for (key, cmd), r in zip(jobs, results):
            if r is None:
                continue
            cond, opp, me = key
            r["cell"] = [cond, opp, me]
            f.write(json.dumps(r) + "\n")
            rows.setdefault((cond, opp), []).append((me, r))

    print(f"candidate {a.cand} {a.cand_env or '(defaults)'} {a.label}")
    hdr = ("cond   opp       n  win%   GD   (95% CI)       GF   GA  SF   SA  pass  ok%  "
           "3+chain contact hardF hardA longG")
    print(hdr)
    tot = {}
    for (cond, opp), lst in rows.items():
        n = len(lst)
        def m(f):
            return sum(f(me, r) for me, r in lst) / n
        gd = [r["goals"][me] - r["goals"][1 - me] for me, r in lst]
        mean = sum(gd) / n
        sd = math.sqrt(sum((g - mean) ** 2 for g in gd) / max(1, n - 1))
        ci = 1.96 * sd / math.sqrt(n)
        win = sum(1.0 if g > 0 else 0.5 if g == 0 else 0.0 for g in gd) / n
        passes = m(lambda me, r: r["passes"][me])
        ok = m(lambda me, r: r["passes_ok"][me])
        print(f"{cond:6s} {opp:8s} {n:3d} {100*win:4.0f} {mean:+5.2f} ({mean-ci:+5.2f}..{mean+ci:+5.2f})"
              f" {m(lambda me, r: r['goals'][me]):4.1f} {m(lambda me, r: r['goals'][1-me]):4.1f}"
              f" {m(lambda me, r: r['shots'][me]):4.1f} {m(lambda me, r: r['shots'][1-me]):4.1f}"
              f" {passes:5.1f} {100*ok/max(passes,1e-9):4.0f}"
              f" {m(lambda me, r: r['chains3'][me]):6.2f}"
              f" {m(lambda me, r: r['contacts']):7.1f}"
              f" {m(lambda me, r: r['hard'][me]):5.1f} {m(lambda me, r: r['hard'][1-me]):5.1f}"
              f" {m(lambda me, r: r['long_goals'][me]):5.2f}")
        t = tot.setdefault(cond, [0, 0.0, 0.0])
        t[0] += 1
        t[1] += mean
        t[2] += win
    for cond, (k, g, w) in tot.items():
        print(f"{cond}: mean GD over opponents {g/k:+.2f}, mean win {100*w/k:.0f}%")


if __name__ == "__main__":
    main()
