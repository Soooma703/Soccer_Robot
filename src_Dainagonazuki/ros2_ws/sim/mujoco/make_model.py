#!/usr/bin/env python3
"""Write the MuJoCo model of the Isaac 5 v 5 scene (sim/isaac/isaac_5v5.py).

The same field (musashi_geometry field yaml), boards, goals, ball and robot
collision shapes as the Isaac scene, so the cloud 3D arena (musashi_arena3d)
and Isaac Sim can be compared scene by scene:

- robot: the primitive colliders of sim/isaac/simplify_collision.BASE_SHAPES
  (lifted the same way as fast_robot.spawn), 17.76 kg, planar joints
  (x, y, yaw) because Isaac locks roll, pitch and height
- ball: FIFA size 5, 0.11 m, 0.43 kg; damping copies the PhysX linear (0.1)
  and angular (0.3) damping of field_builder.add_ball, which gave the ~0.3 m/s^2
  roll-out measured in Isaac
- carpet friction ~0.65 against the ball (PhysX averages 0.6/0.9 and 0.5/0.8)

  python3 make_model.py [out.xml]
"""
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
FIELD_YAML = HERE.parents[1] / 'src' / 'shared' / 'musashi_geometry' / 'config' / 'field_msl.yaml'

MARGIN, BOARD_H, BOARD_T = 1.5, 0.6, 0.1
GOAL_H, POST = 1.0, 0.125
BALL_R, BALL_M = 0.11, 0.43
ROBOT_MASS, ROBOT_IZZ = 17.76, 0.58
BASE_SHAPES = [   # sim/isaac/simplify_collision.py
    ('box', (-0.0475, 0.0, 0.16), (0.415, 0.36, 0.28)),
    ('box', (-0.01, 0.0, 0.16), (0.34, 0.51, 0.28)),
    ('box', (0.205, 0.17, 0.16), (0.09, 0.10, 0.28)),
    ('box', (0.205, -0.17, 0.16), (0.09, 0.10, 0.28)),
    ('cylinder', (0.0, 0.0, 0.50), (0.10, 0.40)),
    ('cylinder', (0.0, 0.0, 0.7265), (0.127, 0.053)),
]
# contact groups: floor-ball, ball-everything, robot-robot, robot-walls; robots never touch the floor
FLOOR = 'contype="2" conaffinity="0"'
BALL = 'contype="1" conaffinity="3"'
ROBOT = 'contype="4" conaffinity="5" solref="0.01 0.3"'
STATIC = 'contype="1" conaffinity="4" solref="0.01 0.3"'
VIS = 'contype="0" conaffinity="0"'


def load_field():
    d = {}
    for line in FIELD_YAML.read_text(encoding='utf-8').splitlines():
        line = line.split('#', 1)[0].strip()
        if ':' in line:
            k, v = (s.strip() for s in line.split(':', 1))
            try:
                d[k] = float(v)
            except ValueError:
                pass
    return d


def box(name, c, size, rgba, cls):
    return (f'<geom name="{name}" type="box" pos="{c[0]:.4f} {c[1]:.4f} {c[2]:.4f}" '
            f'size="{size[0] / 2:.4f} {size[1] / 2:.4f} {size[2] / 2:.4f}" rgba="{rgba}" {cls}/>')


def lines(d):
    L, W, w = d['length'], d['width'], d['line_width']
    hx, hy, z, out = L / 2 - w / 2, W / 2 - w / 2, 0.0005, []
    wh = '0.95 0.95 0.95 1'

    def seg(name, x0, y0, x1, y1):
        ln = math.hypot(x1 - x0, y1 - y0)
        yaw = math.atan2(y1 - y0, x1 - x0)
        out.append(f'<geom name="{name}" type="box" pos="{(x0 + x1) / 2:.4f} {(y0 + y1) / 2:.4f} {z}" '
                   f'euler="0 0 {yaw:.5f}" size="{(ln + w) / 2:.4f} {w / 2:.4f} 0.0005" rgba="{wh}" {VIS}/>')

    seg('l_top', -hx, hy, hx, hy)
    seg('l_bot', -hx, -hy, hx, -hy)
    seg('l_left', -hx, -hy, -hx, hy)
    seg('l_right', hx, -hy, hx, hy)
    seg('l_mid', 0, -hy, 0, hy)
    for k in range(48):
        a0, a1 = 2 * math.pi * k / 48, 2 * math.pi * (k + 1) / 48
        r = d['center_radius']
        seg(f'l_c{k}', r * math.cos(a0), r * math.sin(a0), r * math.cos(a1), r * math.sin(a1))
    for side, tag in ((-1, 'n'), (1, 'p')):
        for name, aw, ad in (('pen', d['penalty_area_width'], d['penalty_area_depth']),
                             ('ga', d['goal_area_width'], d['goal_area_depth'])):
            x0, x1 = side * hx, side * (hx - ad)
            seg(f'l_{name}{tag}a', x0, aw / 2, x1, aw / 2)
            seg(f'l_{name}{tag}b', x0, -aw / 2, x1, -aw / 2)
            seg(f'l_{name}{tag}c', x1, -aw / 2, x1, aw / 2)
    return out


def goal(tag, side, d):
    gw, gd, w = d['goal_width'], d['goal_depth'], d['line_width']
    x_line = side * d['length'] / 2
    xin = x_line + side * (w / 2 + POST / 2)
    xback = x_line + side * (w / 2 + gd)
    xm, dx, wh, net = (xin + xback) / 2, abs(xback - xin), '0.95 0.95 0.95 1', '0.7 0.7 0.7 0.25'
    return [
        box(f'post_{tag}l', (xin, gw / 2 + POST / 2, GOAL_H / 2), (POST, POST, GOAL_H), wh, STATIC),
        box(f'post_{tag}r', (xin, -gw / 2 - POST / 2, GOAL_H / 2), (POST, POST, GOAL_H), wh, STATIC),
        box(f'bar_{tag}', (xin, 0, GOAL_H + POST / 2), (POST, gw + 2 * POST, POST), wh, STATIC),
        box(f'net_{tag}back', (xback, 0, GOAL_H / 2), (0.02, gw, GOAL_H), net, STATIC),
        box(f'net_{tag}top', (xm, 0, GOAL_H), (dx, gw, 0.02), net, STATIC),
        box(f'net_{tag}l', (xm, gw / 2, GOAL_H / 2), (dx, 0.02, GOAL_H), net, STATIC),
        box(f'net_{tag}r', (xm, -gw / 2, GOAL_H / 2), (dx, 0.02, GOAL_H), net, STATIC),
    ]


def robot(team, rid):
    name = f'{team}{rid}'
    team_rgba = '0.1 0.35 1 1' if team == 'b' else '0.95 0.1 0.75 1'
    g = []
    for i, (kind, c, s) in enumerate(BASE_SHAPES):
        if i < 4:   # fast_robot.spawn lifts the lower body so only the wheels touch the carpet
            c, s = (c[0], c[1], c[2] + 0.02), (s[0], s[1], s[2] - 0.04)
        rgba = '0.25 0.25 0.27 1' if i < 4 else '0.6 0.6 0.62 1'
        if kind == 'box':
            g.append(box(f'{name}_c{i}', c, s, rgba, ROBOT + ' friction="0.3 0.005 0.0001"'))
        else:
            g.append(f'<geom name="{name}_c{i}" type="cylinder" pos="{c[0]} {c[1]} {c[2]}" '
                     f'size="{s[0]} {s[1] / 2}" rgba="{rgba}" {ROBOT} friction="0.3 0.005 0.0001"/>')
    g.append(f'<geom name="{name}_ring" type="cylinder" pos="0 0 0.76" size="0.10 0.0075" '
             f'rgba="{team_rgba}" {VIS}/>')
    g.append(f'<geom name="{name}_disc" type="cylinder" pos="0 0 0.775" size="0.06 0.01" '
             f'rgba="0.8 0.8 0.8 1" {VIS}/>')
    g.append(f'<geom name="{name}_nose" type="box" pos="0.12 0 0.31" size="0.04 0.02 0.005" '
             f'rgba="1 1 1 1" {VIS}/>')
    return (f'<body name="{name}" pos="0 0 0">\n'
            f'  <inertial pos="0.0032 0.0001 0.159" mass="{ROBOT_MASS}" diaginertia="0.37 0.56 {ROBOT_IZZ}"/>\n'
            f'  <joint name="{name}_x" type="slide" axis="1 0 0" damping="0"/>\n'
            f'  <joint name="{name}_y" type="slide" axis="0 1 0" damping="0"/>\n'
            f'  <joint name="{name}_yaw" type="hinge" axis="0 0 1" damping="0"/>\n  '
            + '\n  '.join(g) + '\n</body>')


def build():
    d = load_field()
    L, W = d['length'], d['width']
    hx, hy = L / 2 + MARGIN, W / 2 + MARGIN
    bx, by = hx + BOARD_T / 2, hy + BOARD_T / 2
    blk = '0.02 0.02 0.02 1'
    inertia = 0.4 * BALL_M * BALL_R ** 2
    world = [
        f'<geom name="carpet" type="box" pos="0 0 -0.05" size="{hx:.3f} {hy:.3f} 0.05" '
        f'rgba="0.12 0.42 0.06 1" friction="0.65 0.005 0.0001" {FLOOR}/>',
        box('board_n', (-bx, 0, BOARD_H / 2), (BOARD_T, 2 * by + BOARD_T, BOARD_H), blk, STATIC),
        box('board_p', (bx, 0, BOARD_H / 2), (BOARD_T, 2 * by + BOARD_T, BOARD_H), blk, STATIC),
        box('board_l', (0, by, BOARD_H / 2), (2 * bx - BOARD_T, BOARD_T, BOARD_H), blk, STATIC),
        box('board_r', (0, -by, BOARD_H / 2), (2 * bx - BOARD_T, BOARD_T, BOARD_H), blk, STATIC),
    ] + lines(d) + goal('n', -1, d) + goal('p', 1, d)
    bodies = [robot(t, r) for t in ('b', 'm') for r in range(1, 6)]
    # PhysX damping (v *= 1/(1 + c dt)) as joint damping: linear 0.1/s and angular 0.3/s
    ball = (f'<body name="ball" pos="0 0 {BALL_R}">\n'
            f'  <freejoint name="ball"/>\n'
            f'  <inertial pos="0 0 0" mass="{BALL_M}" diaginertia="{inertia:.6f} {inertia:.6f} {inertia:.6f}"/>\n'
            f'  <geom name="ball" type="sphere" size="{BALL_R}" rgba="1 0.85 0 1" {BALL} '
            f'friction="0.65 0.005 0.0001" solref="0.01 0.5" priority="1"/>\n</body>')
    return f'''<mujoco model="musashi_msl_5v5">
  <!-- generated by sim/mujoco/make_model.py; do not edit by hand -->
  <compiler angle="radian"/>
  <option timestep="0.0020833333" integrator="implicitfast" gravity="0 0 -9.81" cone="pyramidal"/>
  <size memory="8M"/>
  <visual><global offwidth="1280" offheight="720"/><quality shadowsize="2048"/>
    <headlight ambient="0.45 0.45 0.45" diffuse="0.5 0.5 0.5"/></visual>
  <default><joint armature="0"/></default>
  <worldbody>
    <light name="sun" pos="0 0 20" dir="0.2 0.3 -1" directional="true" diffuse="0.6 0.6 0.6"/>
    <camera name="broadcast" pos="0 -17 12" xyaxes="1 0 0 0 0.58 0.81" fovy="50"/>
    {chr(10).join('    ' + s for s in world).lstrip()}
{chr(10).join(bodies)}
{ball}
  </worldbody>
</mujoco>
'''


if __name__ == '__main__':
    out = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / 'msl_5v5.xml'
    out.write_text(build(), encoding='utf-8')
    print(out)
