"""Draw musashi_arena trace frames as a grid of field snapshots (PNG).

usage: python3 arena_frames.py trace.csv t_start t_end n_frames out.png
Blue attacks +x, magenta attacks -x. Numbers are robot ids; the letter is the
role (A attacker/Alpha, S supporter/Beta, B blocker/Gamma, M marker/Delta, G goalie).
"""
import csv
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ROLE = {1: 'A', 2: 'S', 3: 'B', 4: 'M', 5: 'G'}


def main():
    path, t0, t1, n, out = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4]), sys.argv[5]
    rows = list(csv.DictReader(open(path)))
    rows = [r for r in rows if t0 <= float(r['t']) <= t1]
    if not rows:
        print('no rows')
        return
    pick = [rows[int(i * (len(rows) - 1) / max(1, n - 1))] for i in range(n)]
    cols = 4
    nrows = (n + cols - 1) // cols
    fig, axes = plt.subplots(nrows, cols, figsize=(cols * 4.4, nrows * 3.0))
    axes = axes.flatten() if n > 1 else [axes]
    for ax, r in zip(axes, pick):
        ax.set_xlim(-12, 12)
        ax.set_ylim(-8, 8)
        ax.set_aspect('equal')
        ax.add_patch(plt.Rectangle((-11, -7), 22, 14, fill=False, lw=0.8))
        ax.plot([0, 0], [-7, 7], 'k-', lw=0.5)
        for s in (-1, 1):
            ax.add_patch(plt.Rectangle((s * 11 - (2.25 if s > 0 else 0), -3.45), 2.25, 6.9, fill=False, lw=0.5))
            ax.plot([s * 11, s * 11], [-1.2, 1.2], 'k-', lw=3)
        for team, color in (('b', 'tab:blue'), ('m', 'm')):
            for i in range(1, 6):
                x, y = float(r[f'{team}{i}_x']), float(r[f'{team}{i}_y'])
                ax.plot(x, y, 'o', color=color, ms=7)
                ax.text(x + 0.25, y + 0.25, f'{i}{ROLE.get(int(r[f"{team}{i}_role"]), "?")}', fontsize=6, color=color)
        ax.plot(float(r['bx']), float(r['by']), 'o', color='orange', ms=5, mec='k')
        ax.set_title(f't = {float(r["t"]):.1f} s', fontsize=8)
        ax.set_xticks([])
        ax.set_yticks([])
    for ax in axes[len(pick):]:
        ax.axis('off')
    fig.tight_layout()
    fig.savefig(out, dpi=90)
    print(out)


if __name__ == '__main__':
    main()
