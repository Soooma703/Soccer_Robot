"""Quick look at the venue layout without Isaac Sim (plain Python + matplotlib).

    python preview_venue.py [--out venue_preview.png] [--crowd 0.65]

Draws the same plan that venue_builder.build_venue() puts into USD: a plan view with
dimensions and two perspective views (the default 5v5 camera and a corner view),
using a tiny painter's-algorithm renderer with flat shading. Approximate looks only.
"""
import argparse
import math
import pathlib
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import PolyCollection  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import venue_builder as vb  # noqa: E402

DIMS = {'length': 22.0, 'width': 14.0, 'line_width': 0.125, 'goal_width': 2.4, 'goal_depth': 1.0,
        'penalty_area_width': 6.9, 'penalty_area_depth': 2.25, 'center_radius': 2.0}
TURF = (0.16, 0.45, 0.10)


def box(c, s, yaw=0.0):
    """Quads of a box centred at c with size s, rotated by yaw about z."""
    hx, hy, hz = s[0] / 2, s[1] / 2, s[2] / 2
    cs, sn = math.cos(yaw), math.sin(yaw)

    def P(x, y, z):
        return (c[0] + cs * x - sn * y, c[1] + sn * x + cs * y, c[2] + z)
    v = [P(x, y, z) for x in (-hx, hx) for y in (-hy, hy) for z in (-hz, hz)]
    idx = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return [[v[i] for i in f] for f in idx]


def scene_polys(plan):
    polys = []   # (quad, colour); ground layers go first so the painter's sort keeps them underneath
    hx, hy = DIMS['length'] / 2, DIMS['width'] / 2
    cx, cy, lx, ly = plan.floor
    mx, my = hx + vb.CARPET_MARGIN, hy + vb.CARPET_MARGIN
    floor = tiles(-lx / 2, -ly / 2, lx / 2, ly / 2, -0.01, vb.FLOOR)
    turf = tiles(-mx, -my, mx, my, 0.0, TURF)
    w = DIMS['line_width']
    white = (0.95, 0.95, 0.95)
    for a, b in (((-hx, hy), (hx, hy)), ((-hx, -hy), (hx, -hy)), ((-hx, -hy), (-hx, hy)), ((hx, -hy), (hx, hy)),
                 ((0, -hy), (0, hy))):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        polys.append((box(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0.002), (L + w, w, 0.0), yaw)[1], white))
    for i in range(48):
        t0, t1 = 2 * math.pi * i / 48, 2 * math.pi * (i + 1) / 48
        r = DIMS['center_radius']
        a, b = (r * math.cos(t0), r * math.sin(t0)), (r * math.cos(t1), r * math.sin(t1))
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        polys.append((box(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0.002), (math.dist(a, b) + w, w, 0), yaw)[1], white))
    bt, bh = vb.BOARD_T, 0.6
    bx, by = mx + bt / 2, my + bt / 2
    black = (0.03, 0.03, 0.03)
    for c, s in (((-bx, 0, bh / 2), (bt, 2 * by + bt, bh)), ((bx, 0, bh / 2), (bt, 2 * by + bt, bh)),
                 ((0, by, bh / 2), (2 * bx, bt, bh)), ((0, -by, bh / 2), (2 * bx, bt, bh))):
        polys += [(q, black) for q in box(c, s)]
    gw = DIMS['goal_width']
    for side in (-1, 1):
        x = side * (hx + 0.06)
        for y in (gw / 2 + 0.06, -gw / 2 - 0.06):
            polys += [(q, white) for q in box((x, y, 0.5), (0.125, 0.125, 1.0))]
        polys += [(q, white) for q in box((x, 0, 1.06), (0.125, gw + 0.25, 0.125))]
    # stand-ins for robots (5 a side) and the ball
    for team, col in ((-1, (0.15, 0.15, 0.18)), (1, (0.15, 0.15, 0.18))):
        for k, (x, y) in enumerate([(10.5, 0), (1.5, 2), (1.5, -2), (2.7, 2), (2.7, -2)]):
            polys += [(q, col) for q in box((team * x, y, 0.4), (0.5, 0.5, 0.8))]
            polys += [(q, (0.1, 0.35, 1.0) if team < 0 else (0.95, 0.1, 0.75)) for q in box((team * x, y, 0.81),
                                                                                         (0.2, 0.2, 0.02))]
    polys += [(q, (1.0, 0.85, 0.0)) for q in box((0, 0, 0.11), (0.22, 0.22, 0.22))]
    lines = [pc for pc in polys if pc[1] == white and pc[0][0][2] < 0.01]
    polys = [pc for pc in polys if not (pc[1] == white and pc[0][0][2] < 0.01)]

    for b in plan.blocks:
        treads, concrete = vb.block_geometry(b)
        polys += [(q, vb.SEAT_COLOURS[b.kind]) for q in treads]
        polys += [(q, vb.CONCRETE) for q in concrete]
    for c, s, yaw, col in plan.banners:
        polys += [(q, col) for q in box(c, s, yaw + math.pi / 2)]
    for x, y, z, yaw, k in plan.people:
        shirt, skin = vb.proto_colours(k)
        cs, sn = math.cos(yaw), math.sin(yaw)

        def W(px, py, pz):
            return (x + cs * px - sn * py, y + sn * px + cs * py, z + pz)
        for c, s, col in (((0.16, 0, 0.07), (0.42, 0.34, 0.14), vb.TROUSERS),
                          ((0.38, 0, -0.15), (0.12, 0.30, 0.50), vb.TROUSERS),
                          ((-0.05, 0, 0.33), (0.24, 0.40, 0.52), shirt),
                          ((-0.03, 0, 0.72), (0.2, 0.2, 0.22), skin)):
            polys += [(q, col) for q in box(W(*c), s, yaw)]
    return floor, turf, lines, polys


def tiles(x0, y0, x1, y1, z, col, step=1.0):
    out = []
    nx, ny = max(1, round((x1 - x0) / step)), max(1, round((y1 - y0) / step))
    for i in range(nx):
        for j in range(ny):
            a, b = x0 + (x1 - x0) * i / nx, x0 + (x1 - x0) * (i + 1) / nx
            c, d = y0 + (y1 - y0) * j / ny, y0 + (y1 - y0) * (j + 1) / ny
            out.append(([(a, c, z), (b, c, z), (b, d, z), (a, d, z)], col))
    return out


def render(ax, polys, eye, target, fov_deg=60.0, aspect=16 / 9):
    eye, target = np.array(eye, float), np.array(target, float)
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    k = 1.0 / math.tan(math.radians(fov_deg) / 2)
    light = np.array([0.4, -0.3, 0.85])
    light /= np.linalg.norm(light)
    out, cols, depth = [], [], []
    layered = [(q, c, layer) for layer, group in enumerate(polys) for q, c in group]
    for q, col, layer in layered:
        P = np.array(q, float)
        d = P - eye
        zc = d @ f
        if np.any(zc < 0.2):
            continue
        xs = k * (d @ r) / zc
        ys = k * (d @ u) / zc
        if xs.max() < -aspect or xs.min() > aspect or ys.max() < -1 or ys.min() > 1:
            continue
        n = np.cross(P[1] - P[0], P[2] - P[0])
        nn = np.linalg.norm(n)
        shade = 0.55 + 0.45 * abs(n @ light) / nn if nn > 1e-9 else 0.8
        out.append(np.c_[xs, ys])
        cols.append(tuple(min(1.0, c * shade) for c in col))
        depth.append((layer, -zc.mean()))
    order = sorted(range(len(depth)), key=depth.__getitem__)
    ax.add_collection(PolyCollection([out[i] for i in order], facecolors=[cols[i] for i in order],
                                     edgecolors=[cols[i] for i in order], linewidths=0.3))
    ax.set_xlim(-aspect, aspect)
    ax.set_ylim(-1, 1)
    ax.set_aspect('equal')
    ax.set_facecolor((0.55, 0.65, 0.8))
    ax.set_xticks([])
    ax.set_yticks([])


def plan_view(ax, plan):
    hx, hy = DIMS['length'] / 2, DIMS['width'] / 2
    mx, my = hx + vb.CARPET_MARGIN, hy + vb.CARPET_MARGIN
    ax.add_patch(Rectangle((-mx, -my), 2 * mx, 2 * my, color=TURF))
    ax.add_patch(Rectangle((-hx, -hy), 2 * hx, 2 * hy, fill=False, ec='white', lw=1))
    ax.plot([0, 0], [-hy, hy], 'w', lw=1)
    ax.add_patch(Rectangle((-mx - 0.1, -my - 0.1), 2 * mx + 0.2, 2 * my + 0.2, fill=False, ec='k', lw=2))
    for b in plan.blocks:
        T = b.rows * vb.ROW_TREAD
        pts = [b.point(0, 0, 0), b.point(b.length, 0, 0), b.point(b.length, T, 0), b.point(0, T, 0)]
        ax.fill([p[0] for p in pts], [p[1] for p in pts], color=vb.SEAT_COLOURS[b.kind], alpha=0.85)
        par = [b.point(0, -vb.FRONT_WALK, 0), b.point(b.length, -vb.FRONT_WALK, 0)]
        ax.plot([p[0] for p in par], [p[1] for p in par], color='0.3', lw=2)
    xs = [p[0] for p in plan.people]
    ys = [p[1] for p in plan.people]
    ax.scatter(xs, ys, s=1.5, c='w', lw=0)
    side_front = hy + vb.CARPET_MARGIN + vb.BOARD_T + vb.SIDE_GAP + vb.FRONT_WALK
    end_front = hx + vb.CARPET_MARGIN + vb.BOARD_T + vb.END_GAP + vb.FRONT_WALK
    ax.annotate('', (0, my + 0.1), (0, side_front), arrowprops=dict(arrowstyle='<->', color='k'))
    ax.text(0.3, (my + side_front) / 2, f'{side_front - my - 0.1:.1f} m', fontsize=7, va='center')
    ax.annotate('', (mx + 0.1, 0.0), (end_front, 0.0), arrowprops=dict(arrowstyle='<->', color='k'))
    ax.text((mx + end_front) / 2, 0.4, f'{end_front - mx - 0.1:.1f} m', fontsize=7, ha='center')
    ax.text(0, -hy + 0.6, 'field 22 x 14 m  /  carpet 25 x 17 m  /  boards 0.6 m', ha='center', fontsize=7,
            color='w')
    ax.set_aspect('equal')
    cx, cy, lx, ly = plan.floor
    ax.set_xlim(-lx / 2, lx / 2)
    ax.set_ylim(-ly / 2, ly / 2)
    ax.set_facecolor(vb.FLOOR)
    ax.set_title('plan (top view)', fontsize=9)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='venue_preview.png')
    ap.add_argument('--crowd', type=float, default=0.65)
    a = ap.parse_args()
    plan = vb.plan_venue(DIMS, crowd=a.crowd)
    polys = scene_polys(plan)
    fig = plt.figure(figsize=(16, 13), dpi=110)
    ax1 = fig.add_axes([0.02, 0.52, 0.47, 0.46])
    plan_view(ax1, plan)
    ax2 = fig.add_axes([0.51, 0.52, 0.47, 0.46])
    render(ax2, polys, eye=(0.0, -15.0, 11.0), target=(0, 0, 0))
    ax2.set_title('default 5v5 camera  eye (0, -15, 11)', fontsize=9)
    ax3 = fig.add_axes([0.02, 0.02, 0.96, 0.48])
    render(ax3, polys, eye=(-19.0, -17.0, 9.0), target=(2.0, 3.0, 0.0), fov_deg=55, aspect=2.0)
    ax3.set_title('corner view', fontsize=9)
    fig.savefig(a.out)
    print(f'{a.out}: {len(plan.blocks)} blocks, {len(plan.people)} spectators, {sum(map(len, polys))} polygons')


if __name__ == '__main__':
    main()
