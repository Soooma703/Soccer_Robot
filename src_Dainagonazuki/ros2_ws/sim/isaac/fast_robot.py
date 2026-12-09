"""Fast robot: full CAD look, one rigid body for physics.

The imported CAD asset is referenced with its "Physics" variant set to "none",
so every visual mesh (rollers included) is drawn exactly as in CAD but none of
its 196 joints is simulated. The robot root becomes a single rigid body with
the CAD mass and centre of mass and a handful of primitive colliders hand-fitted
to the CAD outline (see simplify_collision.BASE_SHAPES).

Driving is holonomic: each physics step the body's planar velocity is set from
cmd_vel (with acceleration limits), which is what three omni wheels do on carpet.
Vertical motion, collisions with the ball and other robots stay physical.
"""
import math

from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics, UsdShade

from simplify_collision import BASE_SHAPES

MASS = 17.76                         # CAD total (battery etc. not in CAD: provisional)
COM = (0.0032, 0.0001, 0.159)        # base_link CoM from the CAD inertials
INERTIA = (0.37, 0.56, 0.58)         # base_link principal inertia, CAD (kg m^2)

# Front fingers and kicker as static parts of the body (ball handling is scripted for now)
# Three wheel contacts (spheres at the omni wheel positions, radius = wheel radius)
WHEEL_R = 0.0571
WHEEL_SPHERES = [(0.111267, -0.19272), (0.111267, 0.19272), (-0.222534, 0.0)]

EXTRA_SHAPES = []   # finger arms left out: they overlap the held-ball position; holding is ball_hold.py


def _collider(stage, path, kind, xyz, size):
    if kind == 'box':
        g = UsdGeom.Cube.Define(stage, path)
        g.CreateSizeAttr(1.0)
        g.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        g.AddScaleOp().Set(Gf.Vec3f(*size))
    elif kind == 'sphere':
        g = UsdGeom.Sphere.Define(stage, path)
        g.CreateRadiusAttr(size[0])
        g.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    else:
        g = UsdGeom.Cylinder.Define(stage, path)
        g.CreateRadiusAttr(size[0])
        g.CreateHeightAttr(size[1])
        g.CreateAxisAttr('Z')
        g.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    g.CreatePurposeAttr(UsdGeom.Tokens.guide)        # invisible in renders
    UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    return g


def spawn(stage, path, asset_usd, x, y, yaw, body_material=None):
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))
    root.AddRotateZOp().Set(math.degrees(yaw))

    visual = stage.DefinePrim(path + '/visual', 'Xform')
    visual.GetReferences().AddReference(asset_usd)
    visual.GetVariantSets().GetVariantSet('Physics').SetVariantSelection('none')

    prim = root.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    mass = UsdPhysics.MassAPI.Apply(prim)
    mass.CreateMassAttr(MASS)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(*COM))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*INERTIA))
    rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    rb.CreateMaxDepenetrationVelocityAttr(1.0)
    # A soccer robot never tips over or climbs another robot: lock roll, pitch and
    # height (PhysX lock flags: pos X=1 Y=2 Z=4, rot X=1 Y=2 Z=4). Without this,
    # pile-ups tipped robots over and stacked them on each other.
    rb.CreateLockedRotAxisAttr(1 | 2)
    rb.CreateLockedPosAxisAttr(4)

    cols = path + '/collision'
    UsdGeom.Scope.Define(stage, cols)
    # lift the lower body a little so only the wheel spheres touch the carpet
    shapes = [(k, (c[0], c[1], c[2] + 0.02) if i < 4 else c, (s[0], s[1], s[2] - 0.04) if i < 4 else s)
              for i, (k, c, s) in enumerate(BASE_SHAPES)]
    shapes += EXTRA_SHAPES
    shapes += [('sphere', (wx, wy, WHEEL_R), (WHEEL_R,)) for wx, wy in WHEEL_SPHERES]
    for i, (kind, xyz, size) in enumerate(shapes):
        g = _collider(stage, f'{cols}/c{i}', kind, xyz, size)
        if body_material is not None:
            UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(
                body_material, UsdShade.Tokens.weakerThanDescendants, 'physics')
    return prim


def disable_asset_colliders(stage, path):
    """CAD collision prims inside the referenced asset must not join the rigid body."""
    n = 0
    for p in stage.Traverse():
        sp = str(p.GetPath())
        if not sp.startswith(path + '/visual'):
            continue
        if p.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)
            n += 1
    return n


class HolonomicDriver:
    """Set planar body velocities from (vx, vy, wz) in each robot's own frame."""

    def __init__(self, view, n, max_acc=3.0, max_alpha=10.0):
        import numpy as np
        self.np = np
        self.view = view
        self.n = n
        self.cmd = np.zeros((n, 3))
        self.vel = np.zeros((n, 3))     # current commanded planar velocity, robot frame
        self.max_acc = max_acc
        self.max_alpha = max_alpha

    def set_cmd(self, i, vx, vy, wz):
        self.cmd[i] = (vx, vy, wz)

    def step(self, dt):
        np = self.np
        dv = np.clip(self.cmd - self.vel, [-self.max_acc * dt] * 2 + [-self.max_alpha * dt],
                     [self.max_acc * dt] * 2 + [self.max_alpha * dt])
        self.vel += dv
        tf = self.view.get_transforms()                       # (n, 7): pos xyz, quat xyzw
        v = self.view.get_velocities()                        # (n, 6): lin xyz, ang xyz
        qx, qy, qz, qw = tf[:, 3], tf[:, 4], tf[:, 5], tf[:, 6]
        yaw = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        c, s = np.cos(yaw), np.sin(yaw)
        out = v.copy()
        out[:, 0] = c * self.vel[:, 0] - s * self.vel[:, 1]
        out[:, 1] = s * self.vel[:, 0] + c * self.vel[:, 1]
        out[:, 3] = 0.0                                       # stay upright
        out[:, 4] = 0.0
        out[:, 5] = self.vel[:, 2]
        self.view.set_velocities(out.astype(np.float32), np.arange(self.n, dtype=np.int32))
