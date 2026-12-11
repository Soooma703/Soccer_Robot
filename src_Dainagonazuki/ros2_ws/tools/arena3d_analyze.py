#!/usr/bin/env python3
"""Why does B (Ver1) get the ball? Classify every change of control in arena3d event logs.

  tools/arena3d_analyze.py <events dir or files...> [--a v2]

A "gain" is a B touch whose previous touch was not B's. Each gain is put in the
bucket of what A was doing just before:
  pass_cut       A passed and B touched the ball first
  shot_save      A shot and B (usually the goalie) touched it
  tackle         an A robot had the ball (touching / holding) and B took it
  loose          nobody of A had touched the ball recently (rebounds, after restarts...)
  v1_restart     B kept the ball after its own restart (kick-off, throw-in...)
Also prints where on the field (thirds, from A's attacking view) B gains the ball.
"""
import argparse
import collections
import json
import pathlib


def load(paths):
    files = []
    for p in paths:
        p = pathlib.Path(p)
        files += sorted(p.glob('*.jsonl')) if p.is_dir() else [p]
    return files


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('paths', nargs='+')
    ap.add_argument('--a', default='v2')
    ap.add_argument('--show', type=int, default=0, help='print the first N gains with context')
    a = ap.parse_args()
    buckets = collections.Counter()
    zones = collections.Counter()
    kick_power = collections.Counter()
    n_files = 0
    shown = 0
    for f in load(a.paths):
        n_files += 1
        evs = [json.loads(line) for line in open(f)]
        last_touch_ver = None
        last_kick = None            # (ver, shot, t)
        b_restart_live = False
        a_team = None
        for e in evs:
            if e['ev'] in ('touch', 'touch_restart', 'kick') and e.get('ver') == a.a:
                a_team = e['team']
            if e['ev'] == 'referee' and e['cmd'] not in ('START', 'STOP'):
                b_restart_live = False
                last_touch_ver = None
                last_kick = None
            if e['ev'] == 'touch_restart' and e.get('ver') != a.a:
                b_restart_live = True
                last_touch_ver = e['ver']
                continue
            if e['ev'] == 'kick':
                last_kick = (e['ver'], e['shot'], e['t'], e.get('power'))
                last_touch_ver = e['ver']
                continue
            if e['ev'] != 'touch':
                continue
            if e['ver'] == a.a:
                last_touch_ver = a.a
                b_restart_live = False
                continue
            # a B touch
            if last_touch_ver != e['ver']:
                if b_restart_live:
                    kind = 'v1_restart'
                elif last_kick and last_kick[0] == a.a and e['t'] - last_kick[2] < 6 and last_touch_ver == a.a:
                    kind = 'shot_save' if last_kick[1] else 'pass_cut'
                    if not last_kick[1]:
                        kick_power[last_kick[3]] += 1
                elif last_touch_ver == a.a:
                    kind = 'tackle'
                else:
                    kind = 'loose'
                buckets[kind] += 1
                x = e['bx'] * (1 if a_team in (0, None) else -1)
                zones['own third' if x < -11 / 3 else ('middle' if x < 11 / 3 else 'attacking third')] += 1
                if shown < a.show:
                    shown += 1
                    print(f'{f.name} t={e["t"]} {kind} ball=({e["bx"]},{e["by"]}) by B robot {e["robot"]}')
            last_touch_ver = e['ver']
            last_kick = None if last_kick and last_kick[0] == a.a else last_kick
    tot = sum(buckets.values())
    print(f'{n_files} matches, B gained the ball {tot} times ({tot / max(1, n_files):.1f} per match)')
    for k, v in buckets.most_common():
        print(f'  {k:12s} {v:4d}  {100 * v / max(1, tot):.0f}%')
    print('  where:', dict(zones))
    if kick_power:
        print('  cut passes by kick power:', dict(sorted(kick_power.items())))


if __name__ == '__main__':
    main()
