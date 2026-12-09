"""Join bench results with logs/load.csv: mean/peak CPU, RAM, Isaac RSS, GPU, VRAM per run.

usage: python summarize_load.py b3_prim_r10_gpu_120 b3_prim_r10_cpu_120 ...
Only the timed part of each run is used (the last `wall_s` seconds before RUN_END),
so start-up and shader compilation are left out.
"""
import csv
import datetime
import json
import pathlib
import re
import sys

HERE = pathlib.Path(__file__).resolve().parent
LOGS = HERE / 'logs'


def t(s):
    return datetime.datetime.strptime(s, '%H:%M:%S')


rows = list(csv.DictReader((LOGS / 'load.csv').open()))
for name in sys.argv[1:]:
    times = (LOGS / f'{name}.times').read_text(encoding='utf-8-sig').split()
    end = t(times[times.index('RUN_END') + 1])
    log = (LOGS / f'{name}.log').read_text(encoding='utf-8', errors='ignore')
    m = re.search(r'BENCH_RESULT (\{.*\})', log)
    res = json.loads(m.group(1)) if m else {}
    wall = res.get('wall_s', 30)
    start = end - datetime.timedelta(seconds=wall + 8)   # +8 s: shutdown after the timed loop
    stop = end - datetime.timedelta(seconds=8)
    sel = [r for r in rows if start <= t(r['time']) <= stop]
    if not sel:
        print(name, 'no load samples')
        continue

    def stat(k):
        v = [float(r[k]) for r in sel if r[k] != '']
        return (round(sum(v) / len(v), 1), round(max(v), 1)) if v else (None, None)

    print(json.dumps({'run': name, 'fps': res.get('fps_mean'), 'rtf': res.get('real_time_factor'),
                      'cpu_pct': stat('cpu_pct'), 'ram_gb': stat('ram_used_gb'), 'isaac_gb': stat('isaac_rss_gb'),
                      'gpu_pct': stat('gpu_pct'), 'vram_mb': stat('vram_mb'), 'samples': len(sel)},
                     ensure_ascii=False))
