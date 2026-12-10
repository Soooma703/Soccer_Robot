"""Build a RoboCup MSL field in a USD stage.

Dimensions come from musashi_geometry's field yaml (the same numbers the
behavior node uses), so the sim and the strategy agree on the field.
Colours follow the team's papers: green carpet, white lines, white goals.
Frame: field centre at the origin, x along the length (goal to goal), z up.
"""
import math
import pathlib

from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt

FIELD_YAML = (pathlib.Path(__file__).resolve().parents[2] / 'src' / 'shared' / 'musashi_geometry'
              / 'config' / 'field_{}.yaml')

GREEN = Gf.Vec3f(0.12, 0.42, 0.06)   # fallback; the carpet is textured from assets/turf_field.jpg
TURF_PNG = pathlib.Path(__file__).resolve().parent / 'assets' / 'turf_field.jpg'   # whole carpet, no repeat (make_turf_texture.py)
WHITE = Gf.Vec3f(0.95, 0.95, 0.95)
LINE_Z = 0.001       # lines sit just above the carpet, visual only
BLACK = Gf.Vec3f(0.02, 0.02, 0.02)
BOARD_H = 0.6        # black boards around the field area [m]
BOARD_T = 0.1
MARGIN = 1.5         # carpet beyond the outer lines (MSL keeps a safety zone around the field)
GOAL_HEIGHT = 1.0    # MSL goal inner height
POST = 0.125         # goal post / bar thickness


def load_field(preset='msl'):
    text = pathlib.Path(str(FIELD_YAML).format(preset)).read_text(encoding='utf-8')
    dims = {}
    for line in text.splitlines():
        line = line.split('#', 1)[0].strip()
        if ':' not in line:
            continue
        k, v = (s.strip() for s in line.split(':', 1))
        try:
            dims[k] = float(v)
        except ValueError:
            pass
    return dims


def _material(stage, path, static, dynamic, restitution):
    mat = UsdShade.Material.Define(stage, path)
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr(static)
    pm.CreateDynamicFrictionAttr(dynamic)
    pm.CreateRestitutionAttr(restitution)
    return mat


def _box(stage, path, center, size, color, collide=False, yaw=0.0):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*center))
    if yaw:
        cube.AddRotateZOp().Set(math.degrees(yaw))
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([color])
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def _line(stage, path, a, b, w):
    (x0, y0), (x1, y1) = a, b
    length = math.hypot(x1 - x0, y1 - y0)
    yaw = math.atan2(y1 - y0, x1 - x0)
    _box(stage, path, ((x0 + x1) / 2, (y0 + y1) / 2, LINE_Z), (length + w, w, 0.002), WHITE, yaw=yaw)


def _arc(stage, path, cx, cy, r, a0, a1, w, segments):
    UsdGeom.Xform.Define(stage, path)
    for i in range(segments):
        t0 = a0 + (a1 - a0) * i / segments
        t1 = a0 + (a1 - a0) * (i + 1) / segments
        p0 = (cx + r * math.cos(t0), cy + r * math.sin(t0))
        p1 = (cx + r * math.cos(t1), cy + r * math.sin(t1))
        _line(stage, f'{path}/s{i:02d}', p0, p1, w)


def _goal(stage, path, x_line, side, d, color):
    """side = -1 for the goal at -x, +1 at +x. Posts and bar collide; the back is a net wall."""
    UsdGeom.Xform.Define(stage, path)
    gw, gd, w = d['goal_width'], d['goal_depth'], d['line_width']
    xin = x_line + side * (w / 2 + POST / 2)           # posts stand just behind the goal line
    xback = x_line + side * (w / 2 + gd)
    for name, y in (('post_l', gw / 2 + POST / 2), ('post_r', -gw / 2 - POST / 2)):
        _box(stage, f'{path}/{name}', (xin, y, GOAL_HEIGHT / 2), (POST, POST, GOAL_HEIGHT), color, collide=True)
    _box(stage, f'{path}/bar', (xin, 0, GOAL_HEIGHT + POST / 2), (POST, gw + 2 * POST, POST), color, collide=True)
    # net: back and sides as thin grey walls so the ball stays in
    grey = Gf.Vec3f(0.6, 0.6, 0.6)
    nets = [
        _box(stage, f'{path}/net_back', (xback, 0, GOAL_HEIGHT / 2), (0.02, gw, GOAL_HEIGHT), grey, collide=True),
        _box(stage, f'{path}/net_top', ((xin + xback) / 2, 0, GOAL_HEIGHT), (abs(xback - xin), gw, 0.02), grey,
             collide=True),
    ]
    for name, y in (('net_l', gw / 2), ('net_r', -gw / 2)):
        nets.append(_box(stage, f'{path}/{name}', ((xin + xback) / 2, y, GOAL_HEIGHT / 2),
                         (abs(xback - xin), 0.02, GOAL_HEIGHT), grey, collide=True))
    for n in nets:                       # the net catches the ball but is not drawn as a solid wall
        UsdGeom.Imageable(n.GetPrim()).MakeInvisible()
    # thin frame outlining the back of the net
    t = 0.03
    xm = (xin + xback) / 2
    dx = abs(xback - xin)
    for name, c, sz in (('frame_back_l', (xback, gw / 2, GOAL_HEIGHT / 2), (t, t, GOAL_HEIGHT)),
                        ('frame_back_r', (xback, -gw / 2, GOAL_HEIGHT / 2), (t, t, GOAL_HEIGHT)),
                        ('frame_back_top', (xback, 0, GOAL_HEIGHT), (t, gw, t)),
                        ('frame_top_l', (xm, gw / 2, GOAL_HEIGHT), (dx, t, t)),
                        ('frame_top_r', (xm, -gw / 2, GOAL_HEIGHT), (dx, t, t)),
                        ('frame_base_l', (xm, gw / 2, t / 2), (dx, t, t)),
                        ('frame_base_r', (xm, -gw / 2, t / 2), (dx, t, t)),
                        ('frame_base_back', (xback, 0, t / 2), (t, gw, t))):
        _box(stage, f'{path}/{name}', c, sz, grey)


def _turf_plane(stage, path, lx, ly):
    mesh = UsdGeom.Mesh.Define(stage, path)
    hx, hy = lx / 2, ly / 2
    mesh.CreatePointsAttr([(-hx, -hy, 0), (hx, -hy, 0), (hx, hy, 0), (-hx, hy, 0)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateNormalsAttr([(0, 0, 1)] * 4)
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set(Vt.Vec2fArray([(0, 0), (1, 0), (1, 1), (0, 1)]))   # one image over the whole carpet
    mat = UsdShade.Material.Define(stage, path + '_mat')
    sh = UsdShade.Shader.Define(stage, path + '_mat/surface')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.95)
    sh.CreateInput('specularColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.02, 0.02, 0.02))
    reader = UsdShade.Shader.Define(stage, path + '_mat/st')
    reader.CreateIdAttr('UsdPrimvarReader_float2')
    reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
    tex = UsdShade.Shader.Define(stage, path + '_mat/tex')
    tex.CreateIdAttr('UsdUVTexture')
    tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(TURF_PNG.as_posix())
    tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
    tex.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('clamp')
    tex.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('clamp')
    tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
    tex.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), 'rgb')
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    return mesh


def build_field(stage, root='/World/field', preset='msl'):
    d = load_field(preset)
    L, W, w = d['length'], d['width'], d['line_width']
    hx, hy = L / 2, W / 2
    UsdGeom.Xform.Define(stage, root)

    # Carpet: one collision slab; friction values are provisional (no measurements yet)
    carpet = _box(stage, f'{root}/carpet', (0, 0, -0.05), (L + 2 * MARGIN, W + 2 * MARGIN, 0.1), GREEN, collide=True)
    carpet_mat = _material(stage, f'{root}/carpet_physics', 0.9, 0.8, 0.0)
    if TURF_PNG.exists():
        UsdGeom.Imageable(carpet.GetPrim()).MakeInvisible()   # collider only; the textured plane is drawn
        _turf_plane(stage, f'{root}/turf', L + 2 * MARGIN, W + 2 * MARGIN)
    UsdShade.MaterialBindingAPI.Apply(carpet.GetPrim()).Bind(
        carpet_mat, UsdShade.Tokens.weakerThanDescendants, 'physics')

    # Black boards around the carpet, like the barriers at a real MSL venue
    # (they collide: robots and balls that leave the safety zone stop there)
    bx, by, bh, bt = hx + MARGIN + BOARD_T / 2, hy + MARGIN + BOARD_T / 2, BOARD_H, BOARD_T
    _box(stage, f'{root}/board_n', (-bx, 0, bh / 2), (bt, 2 * by + bt, bh), BLACK, collide=True)
    _box(stage, f'{root}/board_p', (bx, 0, bh / 2), (bt, 2 * by + bt, bh), BLACK, collide=True)
    _box(stage, f'{root}/board_l', (0, by, bh / 2), (2 * bx - bt, bt, bh), BLACK, collide=True)
    _box(stage, f'{root}/board_r', (0, -by, bh / 2), (2 * bx - bt, bt, bh), BLACK, collide=True)

    lines = f'{root}/lines'
    UsdGeom.Xform.Define(stage, lines)
    # Outer lines (line centres sit w/2 inside the field edge so the outer edge is the field boundary)
    ex, ey = hx - w / 2, hy - w / 2
    _line(stage, f'{lines}/touch_l', (-ex, ey), (ex, ey), w)
    _line(stage, f'{lines}/touch_r', (-ex, -ey), (ex, -ey), w)
    _line(stage, f'{lines}/goal_n', (-ex, -ey), (-ex, ey), w)
    _line(stage, f'{lines}/goal_p', (ex, -ey), (ex, ey), w)
    _line(stage, f'{lines}/half', (0, -ey), (0, ey), w)
    _arc(stage, f'{lines}/center_circle', 0, 0, d['center_radius'], 0, 2 * math.pi, w, 48)
    _box(stage, f'{lines}/center_mark', (0, 0, LINE_Z), (0.15, 0.15, 0.002), WHITE)

    for side, tag in ((-1, 'n'), (1, 'p')):
        gx = side * ex
        for name, aw, ad in (('penalty', d['penalty_area_width'], d['penalty_area_depth']),
                             ('goalarea', d['goal_area_width'], d['goal_area_depth'])):
            x_in = gx - side * ad
            _line(stage, f'{lines}/{name}_{tag}_front', (x_in, -aw / 2), (x_in, aw / 2), w)
            _line(stage, f'{lines}/{name}_{tag}_l', (gx, aw / 2), (x_in, aw / 2), w)
            _line(stage, f'{lines}/{name}_{tag}_r', (gx, -aw / 2), (x_in, -aw / 2), w)
        # penalty mark 3 m from the goal line (MSL)
        _box(stage, f'{lines}/penalty_mark_{tag}', (gx - side * 3.0, 0, LINE_Z), (0.15, 0.15, 0.002), WHITE)
        # corner arcs
        cr = d.get('corner_radius', 0.75)
        for cy, ytag in ((ey, 'l'), (-ey, 'r')):
            # quarter circle between "along the goal line" and "along the touch line", inside the field
            ax = math.atan2(0.0, -side)
            ay = math.atan2(-math.copysign(1.0, cy), 0.0)
            delta = math.atan2(math.sin(ay - ax), math.cos(ay - ax))
            _arc(stage, f'{lines}/corner_{tag}{ytag}', gx, cy, cr, ax, ax + delta, w, 8)
        _goal(stage, f'{root}/goal_{tag}', gx, side, d, WHITE)

    return d


def add_ball(stage, path='/World/ball', pos=(0.0, 0.0), color=Gf.Vec3f(1.0, 0.85, 0.0)):
    """FIFA size-5 ball: 0.22 m diameter, 0.43 kg. Yellow, as in the team's vision papers."""
    r = 0.11
    ball = UsdGeom.Sphere.Define(stage, path)
    ball.CreateRadiusAttr(r)
    ball.AddTranslateOp().Set(Gf.Vec3d(pos[0], pos[1], r))
    ball.CreateDisplayColorAttr([color])
    prim = ball.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(0.43)
    mat = _material(stage, path + '_physics', 0.6, 0.5, 0.6)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, 'physics')
    rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    rb.CreateAngularDampingAttr(0.3)   # rolling resistance stand-in; tune against real ball roll-out
    rb.CreateLinearDampingAttr(0.1)
    return ball
