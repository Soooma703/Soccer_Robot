#!/usr/bin/env python3
"""Run arena3d evaluation jobs from a queue folder (for a faster PC).

Another machine drops job files into QUEUE/jobs/*.json:
  {"id": "x1", "commit": "<sha or branch>", "args": ["--seeds", "400", "--conds", "real", "--a-env", "V2_X=1"]}
The worker checks the commit out in its own clone, builds, runs tools/arena3d_eval.py
with those arguments and writes QUEUE/results/<id>.json (the summary, or an error).
Jobs run one at a time, in name order. Stop with Ctrl+C.

  python3 tools/arena3d_worker.py --queue /mnt/c/.../arena_queue --repo ~/Soccer_Robot
"""
import argparse
import json
import os
import pathlib
import subprocess
import sys
import time


def sh(cmd, cwd):
    print('$', ' '.join(cmd), flush=True)
    return subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--queue', required=True)
    ap.add_argument('--repo', required=True)
    ap.add_argument('--branch', default='claude/project-thread-5lkpya')
    ap.add_argument('--jobs', type=int, default=os.cpu_count())
    a = ap.parse_args()
    q = pathlib.Path(a.queue)
    for d in ('jobs', 'running', 'results', 'done'):
        (q / d).mkdir(parents=True, exist_ok=True)
    repo = pathlib.Path(a.repo).expanduser()
    ws = repo / 'src_Dainagonazuki' / 'ros2_ws'
    built = None
    print(f'worker ready: queue {q}, {a.jobs} parallel matches', flush=True)
    (q / 'worker_alive.txt').write_text(time.strftime('%Y-%m-%d %H:%M:%S'))
    while True:
        jobs = sorted((q / 'jobs').glob('*.json'))
        if not jobs:
            (q / 'worker_alive.txt').write_text(time.strftime('%Y-%m-%d %H:%M:%S'))
            time.sleep(5)
            continue
        jf = jobs[0]
        run_f = q / 'running' / jf.name
        jf.rename(run_f)
        try:
            job = json.loads(run_f.read_text(encoding='utf-8'))
        except Exception as e:  # noqa: BLE001
            (q / 'results' / jf.name).write_text(json.dumps({'error': f'bad job: {e}'}))
            run_f.rename(q / 'done' / jf.name)
            continue
        jid = job.get('id', jf.stem)
        print(f'\n=== job {jid} ===', flush=True)
        t0 = time.time()
        out = {'id': jid, 'job': job}
        commit = job.get('commit', a.branch)
        r = sh(['git', 'fetch', '-q', 'origin', a.branch], repo)
        if r.returncode != 0:
            print(r.stderr, flush=True)
        r = sh(['git', 'checkout', '-q', '--detach', commit if commit != a.branch else 'FETCH_HEAD'], repo)
        if r.returncode != 0:
            out['error'] = 'checkout: ' + r.stderr[-800:]
        else:
            head = sh(['git', 'rev-parse', 'HEAD'], repo).stdout.strip()
            out['commit'] = head
            if head != built:
                r = sh(['bash', 'tools/build_arena3d.sh'], ws)
                if r.returncode != 0:
                    out['error'] = 'build: ' + (r.stdout + r.stderr)[-1500:]
                else:
                    built = head
            if 'error' not in out:
                cmd = [sys.executable, 'tools/arena3d_eval.py', '--jobs', str(a.jobs)] + list(job.get('args', []))
                r = sh(cmd, ws)
                if r.returncode != 0:
                    out['error'] = 'eval: ' + r.stderr[-1500:]
                else:
                    try:
                        out['summary'] = json.loads(r.stdout)
                    except Exception:  # noqa: BLE001
                        out['error'] = 'eval output: ' + r.stdout[-800:]
                    if r.stderr.strip():
                        out['stderr'] = r.stderr[-800:]
        out['seconds'] = round(time.time() - t0, 1)
        (q / 'results' / f'{jid}.json').write_text(json.dumps(out, ensure_ascii=False, indent=1))
        run_f.rename(q / 'done' / jf.name)
        print(f'job {jid} finished in {out["seconds"]} s' + (f' ERROR {out["error"][:200]}' if 'error' in out else ''), flush=True)
        if 'summary' in out:
            for c, v in out['summary'].items():
                print(' ', c, {k: v[k] for k in ('n', 'win', 'draw', 'gf', 'ga', 'opp_gain') if k in v}, flush=True)


if __name__ == '__main__':
    main()
