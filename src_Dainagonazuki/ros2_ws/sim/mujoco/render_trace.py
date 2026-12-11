#!/usr/bin/env python3
"""Render a musashi_arena3d trace (--trace t.csv) to an MP4 or PNG frames.

  MUJOCO_GL=egl python3 render_trace.py t.csv out.mp4 --blue v2 --magenta v1 [--from 30 --to 90]
  python3 render_trace.py t.csv frame.png --at 42.0          (one still)

The top discs show the tactics version (orange = Ver1, green = Ver2, as in Isaac);
the ring under it is the team colour. Needs mujoco, numpy, pillow and ffmpeg.
On a PC with a screen, view the scene live instead with:  python -m mujoco.viewer --mjcf msl_5v5.xml
"""
import argparse
import csv
import os
import pathlib
import subprocess
import sys

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
VERSION_RGBA = {'v1': (1.0, 0.55, 0.0, 1), 'v2': (0.1, 0.85, 0.2, 1)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('trace')
    ap.add_argument('out')
    ap.add_argument('--model', default=str(HERE / 'msl_5v5.xml'))
    ap.add_argument('--blue', default='v2')
    ap.add_argument('--magenta', default='v1')
    ap.add_argument('--from', dest='t0', type=float, default=0.0)
    ap.add_argument('--to', dest='t1', type=float, default=1e9)
    ap.add_argument('--at', type=float, default=None)
    ap.add_argument('--speed', type=float, default=1.0, help='playback speed (2 = twice as fast)')
    ap.add_argument('--width', type=int, default=960)
    ap.add_argument('--height', type=int, default=540)
    ap.add_argument('--camera', default='broadcast')
    ap.add_argument('--events', default=None, help='events jsonl: shows the score')
    a = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(a.model)
    d = mujoco.MjData(m)
    for t, v in (('b', a.blue), ('m', a.magenta)):
        for r in range(1, 6):
            m.geom(f'{t}{r}_disc').rgba = VERSION_RGBA.get(v, (0.8, 0.8, 0.8, 1))
    rows = list(csv.DictReader(open(a.trace)))
    goals = []
    if a.events:
        import json
        for line in open(a.events):
            e = json.loads(line)
            if e['ev'] == 'goal':
                goals.append((e['t'], e['score']))
    jb = m.joint('ball').qposadr[0]
    adr = {f'{t}{r}': [m.joint(f'{t}{r}_{k}').qposadr[0] for k in ('x', 'y', 'yaw')]
           for t in 'bm' for r in range(1, 6)}
    renderer = mujoco.Renderer(m, a.height, a.width)
    dt = float(rows[1]['t']) - float(rows[0]['t']) if len(rows) > 1 else 0.1
    fps = max(1, round(a.speed / dt))

    def frame(row):
        d.qpos[jb:jb + 7] = [float(row[k]) for k in ('bx', 'by', 'bz', 'bqw', 'bqx', 'bqy', 'bqz')]
        for name, (ix, iy, iw) in adr.items():
            d.qpos[ix] = float(row[f'{name}_x'])
            d.qpos[iy] = float(row[f'{name}_y'])
            d.qpos[iw] = float(row[f'{name}_yaw'])
        mujoco.mj_forward(m, d)
        renderer.update_scene(d, camera=a.camera)
        img = Image.fromarray(renderer.render())
        t = float(row['t'])
        score = [0, 0]
        for gt, sc in goals:
            if gt <= t:
                score = sc
        dr = ImageDraw.Draw(img)
        dr.rectangle([8, 8, 330, 34], fill=(0, 0, 0))
        dr.text((14, 14), f't={t:6.1f}s  blue({a.blue}) {score[0]} - {score[1]} magenta({a.magenta})',
                fill=(255, 255, 255))
        return img

    if a.at is not None:
        row = min(rows, key=lambda r: abs(float(r['t']) - a.at))
        frame(row).save(a.out)
        print(a.out)
        return
    sel = [r for r in rows if a.t0 <= float(r['t']) <= a.t1]
    ff = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                           '-s', f'{a.width}x{a.height}', '-r', str(fps), '-i', '-', '-c:v', 'libx264',
                           '-pix_fmt', 'yuv420p', '-crf', '23', a.out], stdin=subprocess.PIPE)
    for row in sel:
        ff.stdin.write(np.asarray(frame(row)).tobytes())
    ff.stdin.close()
    ff.wait()
    print(a.out, len(sel), 'frames')
    sys.stdout.flush()
    os._exit(0)   # skip GL teardown noise


if __name__ == '__main__':
    main()
