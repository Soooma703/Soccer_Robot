"""Summarise musashi_arena results from A's point of view.

usage: python3 arena_summary.py results.jsonl A B
"""
import json
import math
import sys


def main():
    path, a, b = sys.argv[1], sys.argv[2], sys.argv[3]
    rows = [json.loads(line) for line in open(path) if line.strip().startswith('{')]
    keys = ['goals', 'shots', 'kicks', 'passes', 'passes_ok', 'possession', 'swarm']
    tot = {k: [0.0, 0.0] for k in keys}
    w = d = l = 0
    diffs = []
    for r in rows:
        if r['blue'] == a and r['magenta'] == b:
            ia, ib = 0, 1
        elif r['blue'] == b and r['magenta'] == a:
            ia, ib = 1, 0
        else:
            continue
        for k in keys:
            tot[k][0] += r[k][ia]
            tot[k][1] += r[k][ib]
        ga, gb = r['goals'][ia], r['goals'][ib]
        diffs.append(ga - gb)
        if ga > gb:
            w += 1
        elif ga == gb:
            d += 1
        else:
            l += 1
    n = len(diffs)
    if n == 0:
        print('no matches')
        return
    mean = sum(diffs) / n
    sd = math.sqrt(sum((x - mean) ** 2 for x in diffs) / max(1, n - 1))
    print(f'{a} vs {b}: {n} matches  W {w}  D {d}  L {l}  '
          f'(win rate {100.0 * (w + 0.5 * d) / n:.0f}% counting draws as half)')
    print(f'goal difference per match {mean:+.2f} (sd {sd:.2f}, 95% CI {mean - 1.96 * sd / math.sqrt(n):+.2f}'
          f' .. {mean + 1.96 * sd / math.sqrt(n):+.2f})')
    print(f'{"":14s}{a:>10s}{b:>10s}   (per match; possession and swarm averaged)')
    for k in keys:
        div = n
        print(f'{k:14s}{tot[k][0] / div:10.2f}{tot[k][1] / div:10.2f}')


if __name__ == '__main__':
    main()
