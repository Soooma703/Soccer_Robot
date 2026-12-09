"""Sample PC load once a second into logs/load.csv (Ctrl+C to stop).

Columns: wall time, CPU %, RAM used GB, Isaac (kit.exe/python.exe) RSS GB,
GPU util %, VRAM used MB. Run with the system Python (needs psutil and nvidia-smi).
"""
import csv
import datetime
import pathlib
import subprocess
import time

import psutil

out = pathlib.Path(__file__).resolve().parent / 'logs' / 'load.csv'
out.parent.mkdir(exist_ok=True)
new = not out.exists()
with out.open('a', newline='') as f:
    w = csv.writer(f)
    if new:
        w.writerow(['time', 'cpu_pct', 'ram_used_gb', 'isaac_rss_gb', 'gpu_pct', 'vram_mb'])
    psutil.cpu_percent()
    while True:
        time.sleep(1.0)
        cpu = psutil.cpu_percent()
        ram = psutil.virtual_memory().used / 2**30
        rss = 0.0
        for p in psutil.process_iter(['name', 'memory_info']):
            if (p.info['name'] or '').lower() in ('kit.exe', 'python.exe') and p.info['memory_info']:
                if p.info['memory_info'].rss > 2**30:  # only the big Isaac process, not this sampler
                    rss += p.info['memory_info'].rss / 2**30
        try:
            q = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used',
                                '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=5)
            gpu, vram = (s.strip() for s in q.stdout.strip().split(','))
        except Exception:  # noqa: BLE001
            gpu, vram = '', ''
        row = [datetime.datetime.now().strftime('%H:%M:%S'), cpu, round(ram, 2), round(rss, 2), gpu, vram]
        w.writerow(row)
        f.flush()
        print(*row, flush=True)
