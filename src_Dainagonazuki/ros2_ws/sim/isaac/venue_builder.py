"""Spectator stands around the MSL field, for looks only.

Design notes (see docs/venue_design.md):
  * Nothing here gets a CollisionAPI or RigidBodyAPI, so physics never sees it.
  * Stands are a handful of low-poly meshes (one tread mesh + one concrete mesh per block).
  * Spectators are one UsdGeom.PointInstancer with a few seated-person prototypes
    (one per shirt colour), so hundreds of people cost a few draw calls.
  * Everything sits under one Xform (/World/venue) so it can be hidden in one go.

The layout is computed by plan_venue() in plain Python (no pxr), so the same numbers
drive build_venue() in Isaac Sim and the matplotlib preview (preview_venue.py).

Frame: field centre at the origin, x along the length (goal to goal), z up,
the same as field_builder.py.
"""
import math
import random
from dataclasses import dataclass, field

# ---- defaults (metres)
CARPET_MARGIN = 1.5      # field_builder.MARGIN
BOARD_T = 0.1            # field_builder.BOARD_T
SIDE_GAP = 2.5           # board -> first row on the long sides (team area, referee table)
END_GAP = 2.0            # board -> first row behind the goals
ROW_TREAD = 0.85         # depth of one row (seat + leg room)
ROW_RISE = 0.40          # height step between rows
FIRST_ROW_Z = 0.45       # top of the first tread above the floor
AISLE = 1.2              # stair aisle between blocks
PARAPET_H = 0.9          # front wall with banner panels
FRONT_WALK = 0.8         # walkway between the parapet and the first row
SEAT_PITCH = 0.55        # seat spacing along a row

CONCRETE = (0.42, 0.42, 0.44)
SEAT_COLOURS = {'side': (0.10, 0.22, 0.55), 'end': (0.55, 0.10, 0.12)}   # blue long sides, red ends
FLOOR = (0.16, 0.16, 0.17)
BANNER_COLOURS = [(0.95, 0.95, 0.95), (0.05, 0.35, 0.75), (0.95, 0.75, 0.05), (0.85, 0.15, 0.15),
                  (0.10, 0.55, 0.30), (0.15, 0.15, 0.15)]
SHIRT_COLOURS = [(0.85, 0.15, 0.15), (0.12, 0.30, 0.80), (0.95, 0.95, 0.95), (0.12, 0.12, 0.14),
                 (0.95, 0.70, 0.10), (0.15, 0.60, 0.30), (0.55, 0.25, 0.60), (0.95, 0.45, 0.10)]
SKIN = [(0.93, 0.78, 0.65), (0.80, 0.62, 0.48), (0.55, 0.40, 0.30)]
TROUSERS = (0.15, 0.17, 0.25)


@dataclass
class Block:
    """One straight block of stands. u runs along the block, v away from the field."""
    name: str
    origin: tuple          # (x, y) of the front-left corner on the floor
    u: tuple               # unit vector along the block
    v: tuple               # unit vector away from the field
    length: float
    rows: int
    kind: str              # 'side' or 'end'

    def point(self, s, t, z):
        return (self.origin[0] + self.u[0] * s + self.v[0] * t,
                self.origin[1] + self.u[1] * s + self.v[1] * t, z)

    @property
    def facing(self):      # yaw that turns +x to face the field (-v)
        return math.atan2(-self.v[1], -self.v[0])


@dataclass
class VenuePlan:
    blocks: list = field(default_factory=list)
    banners: list = field(default_factory=list)       # (centre, size, yaw, colour)
    people: list = field(default_factory=list)        # (x, y, z_seat, yaw, proto_index)
    floor: tuple = (0.0, 0.0, 0.0, 0.0)              # (cx, cy, lx, ly)


def _blocks_along(prefix, start, end, n_blocks, fixed, axis, sign, rows, kind):
    """Split [start, end] into n_blocks blocks with AISLE gaps; axis 'x' or 'y' runs along."""
    usable = (end - start) - AISLE * (n_blocks - 1)
    bl = usable / n_blocks
    out = []
    for i in range(n_blocks):
        s0 = start + i * (bl + AISLE)
        if axis == 'x':
            out.append(Block(f'{prefix}{i}', (s0, fixed), (1.0, 0.0), (0.0, sign), bl, rows, kind))
        else:
            out.append(Block(f'{prefix}{i}', (fixed, s0), (0.0, 1.0), (sign, 0.0), bl, rows, kind))
    return out


def plan_venue(dims, side_rows=6, end_rows=4, crowd=0.65, seed=7, ends=True):
    """Lay out stands for a field of dims['length'] x dims['width'] (see field_builder.load_field)."""
    hx, hy = dims['length'] / 2, dims['width'] / 2
    board_x = hx + CARPET_MARGIN + BOARD_T     # outer face of the boards
    board_y = hy + CARPET_MARGIN + BOARD_T
    plan = VenuePlan()

    side_front = board_y + SIDE_GAP + FRONT_WALK     # first riser (v=0)
    end_front = board_x + END_GAP + FRONT_WALK
    # long sides run a bit past the boards; the ends fill the gap between the side stands
    span_x = board_x + 0.5
    for sign, tag in ((1, 'l'), (-1, 'r')):
        plan.blocks += _blocks_along(f'side_{tag}', -span_x, span_x, 3, sign * side_front, 'x', sign,
                                     side_rows, 'side')
    if ends:
        span_y = side_front - 0.6
        for sign, tag in ((1, 'p'), (-1, 'n')):
            plan.blocks += _blocks_along(f'end_{tag}', -span_y, span_y, 2, sign * end_front, 'y', sign,
                                         end_rows, 'end')

    # banner panels on the parapet in front of every block (like LED boards at a venue)
    for bi, b in enumerate(plan.blocks):
        n = max(1, int(b.length // 3.0))
        w = b.length / n
        for i in range(n):
            c = b.point((i + 0.5) * w, -FRONT_WALK - 0.04, PARAPET_H / 2)
            plan.banners.append((c, (w - 0.08, 0.04, PARAPET_H - 0.1), b.facing,
                                 BANNER_COLOURS[(i + 2 * bi) % len(BANNER_COLOURS)]))

    # seated spectators
    rnd = random.Random(seed)
    for b in plan.blocks:
        seats = int((b.length - 0.3) // SEAT_PITCH)
        pad = (b.length - seats * SEAT_PITCH) / 2
        for r in range(b.rows):
            z = FIRST_ROW_Z + r * ROW_RISE
            t = r * ROW_TREAD + 0.30          # sit near the front edge, feet on the row below
            for k in range(seats):
                if rnd.random() > crowd:
                    continue
                s = pad + (k + 0.5) * SEAT_PITCH + rnd.uniform(-0.05, 0.05)
                x, y, _ = b.point(s, t, z)
                yaw = b.facing + rnd.uniform(-0.25, 0.25)
                plan.people.append((x, y, z, yaw, rnd.randrange(len(SHIRT_COLOURS) * len(SKIN))))

    ext_x = end_front + end_rows * ROW_TREAD + 3.0 if ends else span_x + 3.0
    ext_y = side_front + side_rows * ROW_TREAD + 3.0
    plan.floor = (0.0, 0.0, 2 * ext_x, 2 * ext_y)
    return plan


def block_geometry(b):
    """Return (tread_quads, concrete_quads): lists of 4-point quads (x, y, z) for one block.

    Treads are the seat-coloured top of each row; concrete is risers, the back wall,
    the parapet and the two ends (closed per row so every polygon is a convex quad).
    """
    treads, concrete = [], []
    L = b.length
    for r in range(b.rows):
        z = FIRST_ROW_Z + r * ROW_RISE
        z0 = 0.0 if r == 0 else z - ROW_RISE
        t0, t1 = r * ROW_TREAD, (r + 1) * ROW_TREAD
        treads.append([b.point(0, t0, z), b.point(L, t0, z), b.point(L, t1, z), b.point(0, t1, z)])
        concrete.append([b.point(0, t0, z0), b.point(L, t0, z0), b.point(L, t0, z), b.point(0, t0, z)])  # riser
        for s in (0.0, L):                                                                          # end caps
            concrete.append([b.point(s, t0, 0), b.point(s, t1, 0), b.point(s, t1, z), b.point(s, t0, z)])
    T = b.rows * ROW_TREAD
    ztop = FIRST_ROW_Z + (b.rows - 1) * ROW_RISE
    concrete.append([b.point(L, T, 0), b.point(0, T, 0), b.point(0, T, ztop + 1.0), b.point(L, T, ztop + 1.0)])
    f = -FRONT_WALK
    concrete.append([b.point(0, f, 0), b.point(L, f, 0), b.point(L, f, PARAPET_H), b.point(0, f, PARAPET_H)])
    return treads, concrete


def proto_colours(i):
    return SHIRT_COLOURS[i % len(SHIRT_COLOURS)], SKIN[i // len(SHIRT_COLOURS)]


# ---------------------------------------------------------------------------- USD
def build_venue(stage, dims, root='/World/venue', mode='full', side_rows=6, end_rows=4, crowd=0.65, seed=7):
    """mode: 'off' (nothing), 'stands' (stands + banners + floor), 'full' (with spectators)."""
    if mode == 'off':
        return None
    from pxr import Gf, Sdf, UsdGeom, Vt

    plan = plan_venue(dims, side_rows, end_rows, crowd if mode == 'full' else 0.0, seed)
    UsdGeom.Xform.Define(stage, root)

    def mesh(path, quads, colour):
        m = UsdGeom.Mesh.Define(stage, path)
        pts = [Gf.Vec3f(*p) for q in quads for p in q]
        m.CreatePointsAttr(pts)
        m.CreateFaceVertexCountsAttr([4] * len(quads))
        m.CreateFaceVertexIndicesAttr(list(range(4 * len(quads))))
        m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        m.CreateDoubleSidedAttr(True)       # quads are wound either way; avoid back-face holes
        m.CreateDisplayColorAttr([Gf.Vec3f(*colour)])
        return m

    # venue floor just under the carpet (the carpet slab top is z=0)
    cx, cy, lx, ly = plan.floor
    mesh(f'{root}/floor', [[(cx - lx / 2, cy - ly / 2, -0.005), (cx + lx / 2, cy - ly / 2, -0.005),
                            (cx + lx / 2, cy + ly / 2, -0.005), (cx - lx / 2, cy + ly / 2, -0.005)]], FLOOR)

    for b in plan.blocks:
        treads, concrete = block_geometry(b)
        mesh(f'{root}/stands/{b.name}_seats', treads, SEAT_COLOURS[b.kind])
        mesh(f'{root}/stands/{b.name}_concrete', concrete, CONCRETE)

    UsdGeom.Xform.Define(stage, f'{root}/banners')
    for i, (c, size, yaw, col) in enumerate(plan.banners):
        cube = UsdGeom.Cube.Define(stage, f'{root}/banners/b{i:03d}')
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(*c))
        cube.AddRotateZOp().Set(math.degrees(yaw) + 90.0)      # panel's long side along the block
        cube.AddScaleOp().Set(Gf.Vec3f(size[0], size[1], size[2]))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*col)])

    if plan.people:
        inst = UsdGeom.PointInstancer.Define(stage, f'{root}/crowd')
        protos = []
        n_proto = len(SHIRT_COLOURS) * len(SKIN)
        for i in range(n_proto):
            shirt, skin = proto_colours(i)
            p = f'{root}/crowd/protos/person{i:02d}'
            UsdGeom.Xform.Define(stage, p)
            # seated person facing +x, seat surface at z=0 (low poly: 3 boxes + 1 sphere)
            # (shins reach 0.40 m down: one row rise, so feet rest on the row in front)
            for name, c, s, col in (('legs', (0.16, 0.0, 0.07), (0.42, 0.34, 0.14), TROUSERS),
                                    ('shins', (0.38, 0.0, -0.15), (0.12, 0.30, 0.50), TROUSERS),
                                    ('torso', (-0.05, 0.0, 0.33), (0.24, 0.40, 0.52), shirt)):
                cube = UsdGeom.Cube.Define(stage, f'{p}/{name}')
                cube.CreateSizeAttr(1.0)
                cube.AddTranslateOp().Set(Gf.Vec3d(*c))
                cube.AddScaleOp().Set(Gf.Vec3f(*s))
                cube.CreateDisplayColorAttr([Gf.Vec3f(*col)])
            head = UsdGeom.Sphere.Define(stage, f'{p}/head')
            head.CreateRadiusAttr(0.11)
            head.AddTranslateOp().Set(Gf.Vec3d(-0.03, 0.0, 0.72))
            head.CreateDisplayColorAttr([Gf.Vec3f(*skin)])
            protos.append(Sdf.Path(p))
        inst.CreatePrototypesRel().SetTargets(protos)
        inst.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f(x, y, z) for x, y, z, _, _ in plan.people]))
        inst.CreateOrientationsAttr(Vt.QuathArray([
            Gf.Quath(math.cos(yaw / 2), Gf.Vec3h(0, 0, math.sin(yaw / 2))) for _, _, _, yaw, _ in plan.people]))
        inst.CreateProtoIndicesAttr(Vt.IntArray([k for *_, k in plan.people]))

    print(f'venue: {mode}, {len(plan.blocks)} stand blocks, {len(plan.banners)} banners, '
          f'{len(plan.people)} spectators (visual only, no collision)', flush=True)
    return plan
