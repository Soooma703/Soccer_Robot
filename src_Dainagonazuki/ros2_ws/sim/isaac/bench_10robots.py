"""Put 10 roller robots, a ball and an MSL field in Isaac Sim and measure speed.

Run with Isaac Sim's Python, in a visible window:
    C:\\isaacsim\\python.bat bench_10robots.py [--robots 10] [--seconds 30] [--dt 0.004166] [--simple]

Each robot drives its three omni wheels so it circles in place; this keeps the
rollers in contact and loaded. Every second the window title and the console
show FPS (app updates per wall second) and the real-time factor (sim seconds per
wall second). A summary goes to bench_result.json.
"""
import argparse
import json
import math
import pathlib
import time

HERE = pathlib.Path(__file__).resolve().parent

ap = argparse.ArgumentParser()
ap.add_argument('--robots', type=int, default=10)
ap.add_argument('--seconds', type=float, default=30.0)
ap.add_argument('--dt', type=float, default=1.0 / 240.0)
ap.add_argument('--simple', action='store_true')
ap.add_argument('--model', default='', help='asset name, e.g. musashi_player_cad_rollers_prim')
ap.add_argument('--gpu', action='store_true', help='GPU dynamics and GPU broadphase')
ap.add_argument('--tag', default='')
ap.add_argument('--iters', type=int, default=0, help='articulation solver position iterations (0 = asset default)')
ap.add_argument('--mode', choices=['full', 'render', 'physics'], default='full',
                help='full: play + render; render: paused, rendering only; '
                     'physics: step PhysX directly, refresh the window twice a second')
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': False, 'width': 1600, 'height': 900})

import carb  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402

name = args.model or ('musashi_player_cad' if args.simple else 'musashi_player_cad_rollers')
robot_usd = (HERE / 'assets' / f'{name}.usdpath').read_text().strip()

omni.usd.get_context().new_stage()
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)

# Physics scene
scene = UsdPhysics.Scene.Define(stage, '/World/physics')
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
px.CreateTimeStepsPerSecondAttr(int(round(1.0 / args.dt)))
px.CreateEnableGPUDynamicsAttr(args.gpu)
px.CreateBroadphaseTypeAttr('GPU' if args.gpu else 'MBP')
px.CreateSolverTypeAttr('TGS')

import sys  # noqa: E402
sys.path.insert(0, str(HERE))
from field_builder import add_ball, build_field  # noqa: E402

build_field(stage)

light = UsdLux.DistantLight.Define(stage, '/World/sun')
light.CreateIntensityAttr(3000)
UsdLux.DomeLight.Define(stage, '/World/sky').CreateIntensityAttr(800)

add_ball(stage)

# Robots: blue on -x half, magenta on +x half
starts = [(-9.5, 0.0), (-6.0, -3.0), (-6.0, 3.0), (-3.0, -1.5), (-3.0, 1.5)]
robots = []
for i in range(args.robots):
    team = 'blue' if i < 5 else 'magenta'
    k = i % 5
    x, y = starts[k]
    yaw = 0.0
    if team == 'magenta':
        x, y, yaw = -x, -y, math.pi
    path = f'/World/{team}/robot{k + 1}'
    prim = stage.DefinePrim(path, 'Xform')
    prim.GetReferences().AddReference(robot_usd)
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.005))
    xf.AddRotateZOp().Set(math.degrees(yaw))
    robots.append(path)

app.update()

if args.iters:
    for path in robots:
        root = stage.GetPrimAtPath(path + '/Geometry/foot_print/base_link')
        art = PhysxSchema.PhysxArticulationAPI.Apply(root)
        art.CreateSolverPositionIterationCountAttr(args.iters)
        art.CreateSolverVelocityIterationCountAttr(1)
    print('articulation iterations set to', args.iters, flush=True)

# Wheel drives (velocity). Geometry from the CAD URDF: wheels at 0.2225 m,
# radius 0.0571 m, axes pointing outward at -60, +60, 180 deg.
R, r = 0.2225, 0.0571
wheel_angles = [math.radians(-60), math.radians(60), math.radians(180)]


def wheel_speeds(vx, vy, wz):
    return [-(-math.sin(t) * vx + math.cos(t) * vy + R * wz) / r for t in wheel_angles]


wheel_attrs = []
for path in robots:
    attrs = []
    for w in range(3):
        found = stage.GetPrimAtPath(f'{path}/Physics/wheel_{w}_joint')
        if not found.IsValid():
            found = None
        if found is None:
            carb.log_error(f'wheel_{w}_joint not found under {path}')
            continue
        attrs.append(found.GetAttribute('drive:angular:physics:targetVelocity'))
    wheel_attrs.append(attrs)
print('robots', len(robots), 'wheel drives', sum(len(a) for a in wheel_attrs), flush=True)

n_joints = sum(1 for p in stage.Traverse() if p.IsA(UsdPhysics.Joint))
n_bodies = sum(1 for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI))
print('joints', n_joints, 'rigid bodies', n_bodies, flush=True)

# Camera view over the field
try:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[0.0, -16.0, 12.0], target=[0.0, 0.0, 0.0])
except Exception as e:  # noqa: BLE001
    print('camera view not set:', e)

timeline = omni.timeline.get_timeline_interface()
from omni.physx import get_physx_interface, get_physx_simulation_interface  # noqa: E402

# Command: circle at 0.5 m/s, 0.5 rad/s, in each robot's own frame
cmd = wheel_speeds(0.5, 0.0, 0.5)
for attrs in wheel_attrs:
    for a, w in zip(attrs, cmd):
        a.Set(math.degrees(w))  # USD angular drives use deg/s

base0 = robots[0] + '/Geometry/foot_print/base_link'
sim_iface = None
if args.mode == 'full':
    timeline.play()
    app.update()
elif args.mode == 'physics':
    sim_iface = get_physx_simulation_interface()
    stage_id = omni.usd.get_context().get_stage_id()
    sim_iface.attach_stage(stage_id)


def base_pos():
    try:
        tr = get_physx_interface().get_rigidbody_transformation(base0)
        return tr['position'] if tr and tr.get('ret_val', True) else None
    except Exception:  # noqa: BLE001
        return None


p_start = base_pos()
frames = 0
sim_t = 0.0
t0 = time.perf_counter()
last = t0
last_frames = 0
last_sim = 0.0
last_win = t0
samples = []
while app.is_running() and time.perf_counter() - t0 < args.seconds:
    if args.mode == 'physics':
        sim_iface.simulate(args.dt, sim_t)
        sim_iface.fetch_results()
        sim_t += args.dt
        if time.perf_counter() - last_win > 0.5:
            app.update()
            last_win = time.perf_counter()
    else:
        app.update()
        if args.mode == 'full':
            sim_t = timeline.get_current_time()
    frames += 1
    now = time.perf_counter()
    if now - last >= 1.0:
        fps = (frames - last_frames) / (now - last)
        rtf = (sim_t - last_sim) / (now - last)
        samples.append({'t': round(now - t0, 2), 'fps': round(fps, 2), 'rtf': round(rtf, 3)})
        unit = 'steps/s' if args.mode == 'physics' else 'FPS'
        print(f'[bench:{args.mode}] t={now - t0:5.1f}s  {unit}={fps:7.1f}  real-time factor={rtf:5.2f}', flush=True)
        last, last_frames, last_sim = now, frames, sim_t

p_end = base_pos()
print('robot1 base start', p_start, 'end', p_end, flush=True)
wall = time.perf_counter() - t0
sim_total = sim_t
result = {
    'model': name,
    'robots': args.robots,
    'joints': n_joints,
    'rigid_bodies': n_bodies,
    'physics_dt': args.dt,
    'gpu': args.gpu,
    'mode': args.mode,
    'iters': args.iters,
    'wall_s': round(wall, 2),
    'sim_s': round(sim_total, 2),
    'frames': frames,
    'fps_mean': round(frames / wall, 2),
    'real_time_factor': round(sim_total / wall, 3),
    'samples': samples,
}
out = HERE / f'bench_result_{name}_{args.robots}{"_gpu" if args.gpu else ""}_{args.mode}{args.tag}.json'
out.write_text(json.dumps(result, indent=2))
print('BENCH_RESULT', json.dumps({k: v for k, v in result.items() if k != 'samples'}), flush=True)
print('BENCH_DONE', out, flush=True)
timeline.stop()
app.close()
