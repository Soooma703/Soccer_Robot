"""Compare logs/drive_roller.json with logs/drive_fast.json (from compare_drive.py).

Each maneuver's path is put in the frame of the robot's pose at the maneuver's
start, so the two runs line up even if earlier maneuvers drifted. Prints a table
and writes logs/drive_compare.json and logs/drive_compare.svg (paths overlaid).
Plain Python, no Isaac Sim needed:  python compare_drive_report.py
"""
import json
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
LOGS = HERE / 'logs'
tag = sys.argv[1] if len(sys.argv) > 1 else ''


def local(log):
    t0, x0, y0, a0 = log[0][:4]
    c, s = math.cos(a0), math.sin(a0)
    out = []
    for t, x, y, a, *_ in log:
        dx, dy = x - x0, y - y0
        da = math.atan2(math.sin(a - a0), math.cos(a - a0))
        out.append((t, c * dx + s * dy, -s * dx + c * dy, da))
    return out


def unwrap(path):
    res, prev, acc = [], None, 0.0
    for t, x, y, a in path:
        if prev is not None:
            d = a - prev
            acc += math.atan2(math.sin(d), math.cos(d))
        prev = a
        res.append((t, x, y, acc))
    return res


def ideal(log):
    """Path the commands would give with perfect, instant tracking."""
    x = y = a = 0.0
    out = [(0.0, 0.0, 0.0, 0.0)]
    for i in range(1, len(log)):
        dt = log[i][0] - log[i - 1][0]
        vx, vy, wz = log[i][4:7]
        c, s = math.cos(a), math.sin(a)
        x += (c * vx - s * vy) * dt
        y += (s * vx + c * vy) * dt
        a += wz * dt
        out.append((log[i][0], x, y, a))
    return out


def stop_index(log):
    """First sample after the commands go to zero for good (start of the final stop)."""
    k = len(log) - 1
    while k > 0 and not any(log[k][4:7]):
        k -= 1
    return k + 1


roll = json.loads((LOGS / f'drive_roller{tag}.json').read_text())
fast = json.loads((LOGS / f'drive_fast{tag}.json').read_text())
rows = []
svg_parts = []
for idx, (mr, mf) in enumerate(zip(roll['maneuvers'], fast['maneuvers'])):
    pr, pf = unwrap(local(mr['log'])), unwrap(local(mf['log']))
    pi = ideal(mr['log'])
    n = min(len(pr), len(pf), len(pi))
    dev = [math.hypot(pr[k][1] - pf[k][1], pr[k][2] - pf[k][2]) for k in range(n)]
    ks = stop_index(mr['log'])
    row = {
        'maneuver': mr['name'],
        'end_gap_m': round(dev[n - 1], 3),
        'max_gap_m': round(max(dev), 3),
        'end_yaw_gap_deg': round(math.degrees(pr[n - 1][3] - pf[n - 1][3]), 1),
        'roller_end_vs_command_m': round(math.hypot(pr[n - 1][1] - pi[n - 1][1], pr[n - 1][2] - pi[n - 1][2]), 3),
        'fast_end_vs_command_m': round(math.hypot(pf[n - 1][1] - pi[n - 1][1], pf[n - 1][2] - pi[n - 1][2]), 3),
        'roller_yaw_vs_command_deg': round(math.degrees(pr[n - 1][3] - pi[n - 1][3]), 1),
        'fast_yaw_vs_command_deg': round(math.degrees(pf[n - 1][3] - pi[n - 1][3]), 1),
        'roller_coast_after_stop_m': round(math.hypot(pr[n - 1][1] - pr[ks - 1][1], pr[n - 1][2] - pr[ks - 1][2]), 3),
        'fast_coast_after_stop_m': round(math.hypot(pf[n - 1][1] - pf[ks - 1][1], pf[n - 1][2] - pf[ks - 1][2]), 3),
    }
    rows.append(row)

    # SVG panel
    W, H, M = 320, 320, 30
    pts = [(p[1], p[2]) for p in pr[:n] + pf[:n] + pi[:n]]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    span = max(max(xs) - min(xs), max(ys) - min(ys), 0.5) * 1.1
    cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
    sc = (W - 2 * M) / span

    def P(x, y):
        return f'{M + (W - 2 * M) / 2 + (x - cx) * sc:.1f},{M + (H - 2 * M) / 2 - (y - cy) * sc:.1f}'

    ox = (idx % 3) * W
    oy = (idx // 3) * (H + 40)
    g = [f'<g transform="translate({ox},{oy})">',
         f'<rect x="2" y="2" width="{W - 4}" height="{H + 36}" fill="none" stroke="#ccc"/>',
         f'<text x="10" y="20" font-size="13">{mr["name"]}</text>']
    for path, col, dash in ((pi, '#999', '4 3'), (pr, '#1f6feb', ''), (pf, '#d1495b', '')):
        g.append(f'<polyline fill="none" stroke="{col}" stroke-width="2" stroke-dasharray="{dash}" points="'
                 + ' '.join(P(p[1], p[2]) for p in path[:n]) + '"/>')
    g.append(f'<text x="10" y="{H + 10}" font-size="11">end gap {row["end_gap_m"]} m, '
             f'max {row["max_gap_m"]} m, yaw {row["end_yaw_gap_deg"]} deg</text>')
    g.append(f'<text x="10" y="{H + 26}" font-size="11">scale bar: 1 m = {sc:.0f} px</text>')
    g.append('</g>')
    svg_parts.append('\n'.join(g))

rows_txt = ['maneuver | end gap m | max gap m | end yaw gap deg | roller vs cmd m | fast vs cmd m | '
            'roller coast m | fast coast m']
for r in rows:
    rows_txt.append(f'{r["maneuver"]} | {r["end_gap_m"]} | {r["max_gap_m"]} | {r["end_yaw_gap_deg"]} | '
                    f'{r["roller_end_vs_command_m"]} | {r["fast_end_vs_command_m"]} | '
                    f'{r["roller_coast_after_stop_m"]} | {r["fast_coast_after_stop_m"]}')
print('\n'.join(rows_txt))
(LOGS / f'drive_compare{tag}.json').write_text(json.dumps(rows, indent=2, ensure_ascii=False))
cols = 3
nrow = (len(svg_parts) + cols - 1) // cols
svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{cols * 320}" height="{nrow * 360 + 30}" '
       'font-family="sans-serif">\n<rect width="100%" height="100%" fill="white"/>\n'
       + '\n'.join(svg_parts)
       + f'\n<text x="10" y="{nrow * 360 + 20}" font-size="12">blue: roller physics (reference), '
       'red: one-body fast robot, grey dashed: command (perfect tracking)</text>\n</svg>\n')
(LOGS / f'drive_compare{tag}.svg').write_text(svg)
print('wrote', LOGS / f'drive_compare{tag}.svg')
