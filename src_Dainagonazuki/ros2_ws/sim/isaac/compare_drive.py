"""Drive one robot through a fixed velocity-command script and log its path.

Two robot models get the same commands so their paths can be compared:
  --robot roller : the CAD robot with every omni-wheel roller simulated (196 joints),
                   driven through its three wheel motors (the reference)
  --robot fast   : the one-rigid-body robot used for 5v5 (fast_robot.py), whose body
                   velocity is set directly
Commands are in the robot frame and change only at frame boundaries (40 Hz), the
same for both. Output: logs/drive_<robot>.json with (t, x, y, yaw) per frame.
Run in a visible window:  C:\\isaacsim\\python.bat compare_drive.py --robot roller
"""
import argparse
import json
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
ap = argparse.ArgumentParser()
ap.add_argument('--robot', choices=['roller', 'fast'], required=True)
ap.add_argument('--model', default='')
ap.add_argument('--hz', type=int, default=0, help='physics steps per second (default roller 240, fast 120)')
ap.add_argument('--frame-rate', type=float, default=40.0)
ap.add_argument('--tag', default='')
args = ap.parse_args()
hz = args.hz or (240 if args.robot == 'roller' else 120)

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': False})

import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

import fast_robot  # noqa: E402
from field_builder import _material, build_field  # noqa: E402

# Maneuvers: (name, [(seconds, vx, vy, wz) ...]) in the robot frame; 'spin_translate'
# moves along the start heading at 1 m/s while spinning at 2 rad/s (open-loop
# counter-rotation of the command by the commanded yaw, identical for both models).
MANEUVERS = [
    ('sudden start + stop 2 m/s', [(1.5, 2.0, 0.0, 0.0), (1.5, 0.0, 0.0, 0.0)]),
    ('sharp turn 1.5 m/s, 3 rad/s', [(1.5, 1.5, 0.0, 3.0), (1.0, 0.0, 0.0, 0.0)]),
    ('diagonal 1 m/s + 1 m/s', [(2.0, 1.0, 1.0, 0.0), (1.0, 0.0, 0.0, 0.0)]),
    ('move while spinning 1 m/s, 2 rad/s', [(3.0, 'spin', 1.0, 2.0), (1.0, 0.0, 0.0, 0.0)]),
    ('spin in place 6 rad/s', [(1.5, 0.0, 0.0, 6.0), (1.0, 0.0, 0.0, 0.0)]),
]
START = (-8.0, -4.0, 0.0)
WHEEL_R, WHEEL_L = 0.0571, 0.2225
WHEEL_ANG = [math.radians(-60), math.radians(60), math.radians(180)]   # wheel_0..2, axis outward

omni.usd.get_context().new_stage()
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
scene = UsdPhysics.Scene.Define(stage, '/World/physics')
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
px.CreateTimeStepsPerSecondAttr(hz)
px.CreateEnableGPUDynamicsAttr(False)
px.CreateSolverTypeAttr('TGS')
build_field(stage)
UsdLux.DistantLight.Define(stage, '/World/sun').CreateIntensityAttr(1500)
UsdLux.DomeLight.Define(stage, '/World/sky').CreateIntensityAttr(450)

path = '/World/robot'
if args.robot == 'fast':
    name = args.model or 'musashi_player_cad_rollers_merged'
    usd = (HERE / 'assets' / f'{name}.usdpath').read_text().strip()
    fast_robot.spawn(stage, path, usd, START[0], START[1], START[2],
                     _material(stage, '/World/robot_body_physics', 0.3, 0.3, 0.3))
    app.update()
    fast_robot.disable_asset_colliders(stage, path)
    body = path
else:
    name = args.model or 'musashi_player_cad_rollers_prim'
    usd = (HERE / 'assets' / f'{name}.usdpath').read_text().strip()
    prim = stage.DefinePrim(path, 'Xform')
    prim.GetReferences().AddReference(usd)
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(START[0], START[1], 0.005))
    xf.AddRotateZOp().Set(math.degrees(START[2]))
    app.update()
    body = path + '/Geometry/foot_print/base_link'
    wheel_attrs = [stage.GetPrimAtPath(f'{path}/Physics/wheel_{w}_joint')
                   .GetAttribute('drive:angular:physics:targetVelocity') for w in range(3)]
    assert all(a.IsValid() for a in wheel_attrs), 'wheel drives not found'
app.update()

try:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[START[0] - 2.0, START[1] - 7.0, 6.0], target=[START[0] + 2.5, START[1] + 1.5, 0.0])
except Exception as e:  # noqa: BLE001
    print('camera view not set:', e)

timeline = omni.timeline.get_timeline_interface()
timeline.set_time_codes_per_second(args.frame_rate)
timeline.set_target_framerate(args.frame_rate)
import carb  # noqa: E402
carb.settings.get_settings().set('/app/runLoops/main/rateLimitEnabled', False)
carb.settings.get_settings().set('/app/player/useFixedTimeStepping', True)   # one frame = 1/frame_rate of sim time
from omni.physx import get_physx_interface  # noqa: E402

sim = {'t': 0.0}
sub = get_physx_interface().subscribe_physics_step_events(lambda dt: sim.__setitem__('t', sim['t'] + dt))
timeline.play()
if args.robot == 'fast':
    import omni.physics.tensors as tensors  # noqa: E402
    get_physx_interface().force_load_physics_from_usd()
    for _ in range(3):
        app.update()
    sv = tensors.create_simulation_view('numpy', stage_id=omni.usd.get_context().get_stage_id())
    drv = fast_robot.HolonomicDriver(sv.create_rigid_body_view([path]), 1)
    drive_sub = get_physx_interface().subscribe_physics_on_step_events(drv.step, True, 1)
else:
    app.update()


def pose():
    tr = get_physx_interface().get_rigidbody_transformation(body)
    p, q = tr['position'], tr['rotation']   # rotation: x y z w
    yaw = math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
    return float(p[0]), float(p[1]), yaw


def command(vx, vy, wz):
    if args.robot == 'fast':
        drv.set_cmd(0, vx, vy, wz)
    else:
        for a, t in zip(wheel_attrs, WHEEL_ANG):
            w = -(-math.sin(t) * vx + math.cos(t) * vy + WHEEL_L * wz) / WHEEL_R
            a.Set(math.degrees(w))   # USD angular drive targets are deg/s


def frame():
    app.update()


# let the robot settle on its wheels
command(0, 0, 0)
for _ in range(int(1.0 * args.frame_rate)):
    frame()

out = {'robot': args.robot, 'model': name, 'physics_hz': hz, 'frame_rate': args.frame_rate, 'maneuvers': []}
for mname, segs in MANEUVERS:
    log = []
    t0 = sim['t']
    x0, y0, yaw0 = pose()
    log.append([0.0, x0, y0, yaw0, 0.0, 0.0, 0.0])
    t_seg = 0.0
    for secs, a, b, wz in segs:
        for k in range(int(round(secs * args.frame_rate))):
            tc = t_seg + k / args.frame_rate
            if a == 'spin':
                th = wz * tc        # commanded heading change so far
                vx, vy = b * math.cos(th), -b * math.sin(th)
            else:
                vx, vy = a, b
            command(vx, vy, wz)
            frame()
            x, y, yaw = pose()
            log.append([round(sim['t'] - t0, 4), x, y, yaw, vx, vy, wz])
        t_seg += secs
    out['maneuvers'].append({'name': mname, 'log': log})
    print('DRIVE', mname, 'end', [round(v, 3) for v in log[-1][1:4]], flush=True)

dst = HERE / 'logs' / f'drive_{args.robot}{args.tag}.json'
dst.write_text(json.dumps(out))
print('DRIVE_DONE', dst, flush=True)
timeline.stop()
app.close()
