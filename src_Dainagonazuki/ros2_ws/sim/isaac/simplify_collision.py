"""Make a copy of the CAD URDF whose collisions are simple shapes (boxes, cylinders).

Visual meshes stay as they are. Roller collisions are already spheres and are
kept. Everything else that collides through CAD meshes is replaced:

  base_link     314 convex meshes -> boxes and cylinders hand-fitted to the
                CAD outline (lower body with the front ball notch, mast, mirror)
  ballwheel_*   17 meshes each   -> one cylinder along the joint axis
  finger arms, finger wheels, kicker -> one box (CAD bounding box) each

The fitted numbers were measured from the CAD collision meshes (see
fit_report below, printed when run). Run prepare_urdf.py first.

usage: python simplify_collision.py [--simple]
"""
import argparse
import math
import pathlib
import struct
import xml.etree.ElementTree as ET

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent

# base_link primitives, base_link frame (x forward, z up, origin on the floor).
# (kind, centre xyz, size): box size = (dx, dy, dz); cylinder size = (radius, length)
BASE_SHAPES = [
    # lower body z 0.02..0.30: two crossed boxes make a rough octagon behind the notch
    ('box', (-0.0475, 0.0, 0.16), (0.415, 0.36, 0.28)),     # x -0.255..0.16, |y| < 0.18
    ('box', (-0.01, 0.0, 0.16), (0.34, 0.51, 0.28)),        # x -0.18..0.16,  |y| < 0.255
    # jaws either side of the ball notch, x 0.16..0.25, |y| 0.12..0.22
    ('box', (0.205, 0.17, 0.16), (0.09, 0.10, 0.28)),
    ('box', (0.205, -0.17, 0.16), (0.09, 0.10, 0.28)),
    # mast z 0.30..0.70 and mirror z 0.70..0.753
    ('cylinder', (0.0, 0.0, 0.50), (0.10, 0.40)),
    ('cylinder', (0.0, 0.0, 0.7265), (0.127, 0.053)),
]


def read_stl(path):
    b = pathlib.Path(path).read_bytes()
    if b[:5] == b'solid' and b'facet' in b[:512]:
        v = [list(map(float, ln.split()[1:4])) for ln in b.decode(errors='ignore').splitlines()
             if ln.strip().startswith('vertex')]
        return np.array(v)
    n = struct.unpack('<I', b[80:84])[0]
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3).astype(float)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def collision_points(link):
    pts = []
    for c in link.findall('collision'):
        m = c.find('geometry/mesh')
        if m is None:
            continue
        v = read_stl(m.get('filename'))
        if m.get('scale'):
            v = v * np.array(list(map(float, m.get('scale').split())))
        o = c.find('origin')
        if o is not None:
            R = rpy_matrix(*map(float, (o.get('rpy') or '0 0 0').split()))
            v = v @ R.T + np.array(list(map(float, (o.get('xyz') or '0 0 0').split())))
        pts.append(v)
    return np.vstack(pts) if pts else None


def rpy_for_axis(axis):
    """rpy that turns +z onto the given axis (URDF cylinders run along z)."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    pitch = math.atan2(math.hypot(a[0], a[1]), a[2])
    yaw = math.atan2(a[1], a[0])
    return 0.0, pitch, yaw


def collision_el(name, kind, xyz, size, rpy=(0, 0, 0)):
    c = ET.Element('collision', {'name': name})
    ET.SubElement(c, 'origin', {'xyz': ' '.join(f'{v:.5f}' for v in xyz),
                                'rpy': ' '.join(f'{v:.5f}' for v in rpy)})
    g = ET.SubElement(c, 'geometry')
    if kind == 'box':
        ET.SubElement(g, 'box', {'size': ' '.join(f'{v:.5f}' for v in size)})
    else:
        ET.SubElement(g, 'cylinder', {'radius': f'{size[0]:.5f}', 'length': f'{size[1]:.5f}'})
    return c


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--simple', action='store_true')
    args = ap.parse_args()
    name = 'musashi_player_cad' if args.simple else 'musashi_player_cad_rollers'
    src = HERE / 'assets' / f'{name}.urdf'
    tree = ET.parse(src)
    robot = tree.getroot()
    joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
    report = []
    for link in robot.findall('link'):
        ln = link.get('name')
        meshes = [c for c in link.findall('collision') if c.find('geometry/mesh') is not None]
        if not meshes:
            continue
        pts = collision_points(link)
        for c in meshes:
            link.remove(c)
        if ln == 'base_link':
            for i, (kind, xyz, size) in enumerate(BASE_SHAPES):
                link.append(collision_el(f'base_{i}', kind, xyz, size))
            report.append(f'base_link: {len(meshes)} meshes -> {len(BASE_SHAPES)} primitives '
                          f'(CAD bbox {pts.min(0).round(3)} .. {pts.max(0).round(3)})')
            continue
        j = joints.get(ln)
        axis = list(map(float, j.find('axis').get('xyz').split())) if j is not None and j.find('axis') is not None \
            else None
        if axis is not None and ('ballwheel' in ln or 'finger' in ln and 'wheel' in ln):
            a = np.asarray(axis) / np.linalg.norm(axis)
            along = pts @ a
            centre_axis = (along.max() + along.min()) / 2
            radial = pts - np.outer(along, a)
            centre_r = (radial.max(0) + radial.min(0)) / 2
            centre = centre_r + centre_axis * a
            radius = np.linalg.norm(radial - centre_r, axis=1).max()
            length = along.max() - along.min()
            link.append(collision_el(f'{ln}_cyl', 'cylinder', centre, (radius, length), rpy_for_axis(a)))
            report.append(f'{ln}: {len(meshes)} meshes -> cylinder r={radius:.4f} len={length:.4f}')
        else:
            lo, hi = pts.min(0), pts.max(0)
            link.append(collision_el(f'{ln}_box', 'box', (lo + hi) / 2, hi - lo))
            report.append(f'{ln}: {len(meshes)} meshes -> box {np.round(hi - lo, 4)}')
    out = HERE / 'assets' / f'{name}_prim.urdf'
    ET.indent(tree)
    tree.write(out, encoding='utf-8', xml_declaration=True)
    print('\n'.join(report))
    print(out)


if __name__ == '__main__':
    main()
