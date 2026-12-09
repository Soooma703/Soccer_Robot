"""Convert the CAD roller URDF to USD with Isaac Sim's URDF importer.

Run with Isaac Sim's Python, in a visible window:
    C:\\isaacsim\\python.bat import_robot.py [--simple]

Writes assets/<name>/... and prints the USD path. Run prepare_urdf.py first.
Wheel joints get velocity drives, finger and kicker joints position drives;
rollers and the ball-handling wheels stay passive (CAD damping only).
"""
import argparse
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent

ap = argparse.ArgumentParser()
ap.add_argument('--simple', action='store_true')
ap.add_argument('--merge', action='store_true', help='merge meshes (fewer prims, same look)')
ap.add_argument('--model', default='', help='asset name, e.g. musashi_player_cad_rollers_prim')
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': False})

import omni.kit.app  # noqa: E402
ext = omni.kit.app.get_app().get_extension_manager()
ext.set_extension_enabled_immediate('isaacsim.asset.importer.urdf', True)

from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig  # noqa: E402
from pxr import Usd, UsdPhysics  # noqa: E402

name = args.model or ('musashi_player_cad' if args.simple else 'musashi_player_cad_rollers')
urdf = HERE / 'assets' / f'{name}.urdf'
out_dir = HERE / 'assets' / name
out_dir.mkdir(parents=True, exist_ok=True)

cfg = URDFImporterConfig(
    urdf_path=str(urdf),
    usd_path=str(out_dir),
    merge_mesh=args.merge,
    collision_from_visuals=False,
    collision_type='Convex Hull',
    allow_self_collision=False,
    fix_base=False,
)
usd_path = URDFImporter(cfg).import_urdf()
print('IMPORTED', usd_path, flush=True)

# Drives. Values are provisional: wheel effort 20 Nm / 80 rad/s from the URDF limits.
stage = Usd.Stage.Open(usd_path)
# The converter puts physics behind a "Physics" variant set with no default;
# select the PhysX flavour so the robot is simulated when referenced.
root = stage.GetDefaultPrim()
vs = root.GetVariantSets().GetVariantSet('Physics')
print('Physics variants', vs.GetVariantNames(), flush=True)
vs.SetVariantSelection('physx')
counts = {'wheel': 0, 'hold': 0, 'joints': 0}
for prim in stage.Traverse():
    if not prim.IsA(UsdPhysics.RevoluteJoint):
        continue
    counts['joints'] += 1
    n = prim.GetName()
    if n in ('wheel_0_joint', 'wheel_1_joint', 'wheel_2_joint'):
        d = UsdPhysics.DriveAPI.Apply(prim, 'angular')
        d.CreateTypeAttr('force')
        d.CreateStiffnessAttr(0.0)
        d.CreateDampingAttr(1.0e4)
        d.CreateMaxForceAttr(20.0)
        d.CreateTargetVelocityAttr(0.0)
        counts['wheel'] += 1
    elif n in ('finger_left_arm_joint', 'finger_right_arm_joint', 'kicker_joint'):
        d = UsdPhysics.DriveAPI.Apply(prim, 'angular')
        d.CreateTypeAttr('force')
        d.CreateStiffnessAttr(1.0e3)
        d.CreateDampingAttr(50.0)
        d.CreateMaxForceAttr(300.0 if n == 'kicker_joint' else 30.0)
        d.CreateTargetPositionAttr(0.0)
        counts['hold'] += 1
stage.GetRootLayer().Save()
print('DRIVES', counts, flush=True)
(HERE / 'assets' / f'{name}.usdpath').write_text(usd_path)
print('IMPORT_DONE', flush=True)
app.close()
sys.exit(0)
