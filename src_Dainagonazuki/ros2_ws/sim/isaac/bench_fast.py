"""10 robots with the full CAD look, one rigid body each, MSL field, 3D ball. Measure speed.

Run with Isaac Sim's Python, in a visible window:
    C:\\isaacsim\\python.bat bench_fast.py [--robots 10] [--seconds 30] [--hz 120] [--fabric]

Robots drive in circles; every 2 s the ball gets a lofted kick so its 3D flight,
bounce and spin are exercised while measuring.
"""
import argparse
import json
import math
import pathlib
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

ap = argparse.ArgumentParser()
ap.add_argument('--robots', type=int, default=10)
ap.add_argument('--seconds', type=float, default=30.0)
ap.add_argument('--hz', type=int, default=120, help='physics steps per second')
ap.add_argument('--model', default='musashi_player_cad_rollers')
ap.add_argument('--fabric', action='store_true', help='keep physics results in Fabric, skip USD writes')
ap.add_argument('--gpu', action='store_true')
ap.add_argument('--tag', default='')
ap.add_argument('--uncapped', action='store_true', help='do not hold the app at frame_rate (measure headroom)')
ap.add_argument('--frame-rate', type=float, default=30.0, help='sim seconds advanced per app frame = 1/frame_rate')
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': False, 'width': 1600, 'height': 900})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

if args.fabric:
    omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate('omni.physx.fabric', True)
    carb.settings.get_settings().set('/physics/updateToUsd', False)
    carb.settings.get_settings().set('/physics/updateVelocitiesToUsd', False)

import fast_robot  # noqa: E402
from field_builder import _material, add_ball, build_field  # noqa: E402

robot_usd = (HERE / 'assets' / f'{args.model}.usdpath').read_text().strip()

omni.usd.get_context().new_stage()
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)

scene = UsdPhysics.Scene.Define(stage, '/World/physics')
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
px.CreateTimeStepsPerSecondAttr(args.hz)
px.CreateEnableGPUDynamicsAttr(args.gpu)
px.CreateBroadphaseTypeAttr('GPU' if args.gpu else 'MBP')
px.CreateSolverTypeAttr('TGS')
px.CreateEnableCCDAttr(True)

build_field(stage)
UsdLux.DistantLight.Define(stage, '/World/sun').CreateIntensityAttr(1500)
UsdLux.DomeLight.Define(stage, '/World/sky').CreateIntensityAttr(450)
ball = add_ball(stage, pos=(-8.5, 0.0))
PhysxSchema.PhysxRigidBodyAPI(ball.GetPrim()).CreateEnableCCDAttr(True)

body_mat = _material(stage, '/World/robot_body_physics', 0.3, 0.3, 0.3)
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
    fast_robot.spawn(stage, path, robot_usd, x, y, yaw, body_mat)
    robots.append(path)
app.update()
off = sum(fast_robot.disable_asset_colliders(stage, p) for p in robots)
n_bodies = sum(1 for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI))
n_joints = sum(1 for p in stage.Traverse() if p.IsA(UsdPhysics.Joint))
n_meshes = sum(1 for p in stage.Traverse() if p.IsA(UsdGeom.Mesh))
print('robots', len(robots), 'rigid bodies', n_bodies, 'joints', n_joints,
      'visual meshes', n_meshes, 'asset colliders disabled', off, flush=True)

try:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[-4.0, -14.0, 9.0], target=[-5.0, 0.0, 0.0])
except Exception as e:  # noqa: BLE001
    print('camera view not set:', e)

timeline = omni.timeline.get_timeline_interface()
# Each app frame advances 1/frame_rate of sim time, so FPS >= frame_rate means real time or faster.
timeline.set_time_codes_per_second(args.frame_rate)
if not args.uncapped:
    timeline.set_target_framerate(args.frame_rate)
carb.settings.get_settings().set('/app/runLoops/main/rateLimitEnabled', False)
carb.settings.get_settings().set('/app/player/useFixedTimeStepping', True)
import omni.physics.tensors as tensors  # noqa: E402
from omni.physx import get_physx_interface  # noqa: E402

timeline.play()
get_physx_interface().force_load_physics_from_usd()
for _ in range(3):
    app.update()
sim_view = tensors.create_simulation_view('numpy', stage_id=omni.usd.get_context().get_stage_id())
robot_view = sim_view.create_rigid_body_view(robots)
ball_view = sim_view.create_rigid_body_view(['/World/ball'])
print('tensor view count', robot_view.count, flush=True)
drv = fast_robot.HolonomicDriver(robot_view, robot_view.count)
for i in range(robot_view.count):
    drv.set_cmd(i, 0.8, 0.0, 0.8)   # circles of about 1 m radius

state = {'t': 0.0, 'next_kick': 1.0, 'kicks': 0, 'max_ball_z': 0.0}
dt = 1.0 / args.hz


def on_step(step_dt):
    state['t'] += step_dt


def control(frame_dt):
    drv.step(frame_dt)
    if state['t'] >= state['next_kick']:
        # lofted kick with backspin from the ball's current position, alternating direction
        d = 1.0 if state['kicks'] % 2 == 0 else -1.0
        v = np.array([[d * 6.0, 0.5, 4.0, 0.0, -d * 20.0, 0.0]], dtype=np.float32)
        ball_view.set_velocities(v, np.array([0], dtype=np.int32))
        state['kicks'] += 1
        state['next_kick'] += 2.0
    z = float(ball_view.get_transforms()[0, 2])
    state['max_ball_z'] = max(state['max_ball_z'], z)


sub = get_physx_interface().subscribe_physics_step_events(on_step)

frames = 0
t0 = time.perf_counter()
last, last_frames, last_sim = t0, 0, 0.0
samples = []
shot_done = False
while app.is_running() and time.perf_counter() - t0 < args.seconds:
    control(1.0 / args.frame_rate)
    app.update()
    frames += 1
    now = time.perf_counter()
    if now - last >= 1.0:
        fps = (frames - last_frames) / (now - last)
        rtf = (state['t'] - last_sim) / (now - last)
        samples.append({'t': round(now - t0, 2), 'fps': round(fps, 2), 'rtf': round(rtf, 3)})
        print(f'[fast] t={now - t0:5.1f}s  FPS={fps:6.1f}  real-time factor={rtf:5.2f}', flush=True)
        last, last_frames, last_sim = now, frames, state['t']
    if not shot_done and now - t0 > 8.0:
        try:
            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
            shot = HERE / 'logs' / f'screenshot_fast_{args.robots}{args.tag}.png'
            capture_viewport_to_file(get_active_viewport(), str(shot))
            print('SCREENSHOT', shot, flush=True)
        except Exception as e:  # noqa: BLE001
            print('screenshot failed:', e, flush=True)
        shot_done = True

wall = time.perf_counter() - t0
pos = robot_view.get_transforms()[:, :3]
result = {
    'model': args.model + ' (one rigid body per robot, full CAD visuals)',
    'robots': args.robots, 'rigid_bodies': n_bodies, 'joints': n_joints, 'visual_meshes': n_meshes,
    'physics_hz': args.hz, 'frame_rate': args.frame_rate, 'uncapped': args.uncapped, 'fabric': args.fabric, 'gpu': args.gpu,
    'wall_s': round(wall, 2), 'sim_s': round(state['t'], 2), 'frames': frames,
    'fps_mean': round(frames / wall, 2), 'real_time_factor': round(state['t'] / wall, 3),
    'ball_kicks': state['kicks'], 'ball_max_height_m': round(state['max_ball_z'], 2),
    'robot1_end_xyz': [round(float(v), 3) for v in pos[0]],
    'samples': samples,
}
tag = f'_hz{args.hz}' + ('_fabric' if args.fabric else '') + ('_gpu' if args.gpu else '') + args.tag
out = HERE / f'bench_fast_{args.robots}{tag}.json'
out.write_text(json.dumps(result, indent=2))
print('BENCH_RESULT', json.dumps({k: v for k, v in result.items() if k != 'samples'}), flush=True)
print('BENCH_DONE', out, flush=True)
sub = None
timeline.stop()
app.close()
