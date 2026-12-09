"""Check the force-approximated ball hold (ball_hold.py) with one robot, no ROS.

The robot starts with the ball at its mouth and runs a fixed command script
(dribble forward, curve, sharp stop, back up, spin in place, strafe). It prints, per
phase, the share of time the ball was held and how far it ended from the hold point.
Run in a visible window:  C:\\isaacsim\\python.bat test_ball_hold.py
"""
import argparse
import json
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
ap = argparse.ArgumentParser()
ap.add_argument('--model', default='musashi_player_cad_rollers_merged')
ap.add_argument('--hz', type=int, default=120)
ap.add_argument('--frame-rate', type=float, default=40.0)
ap.add_argument('--max-force', type=float, default=None)
ap.add_argument('--k', type=float, default=None)
ap.add_argument('--c', type=float, default=None)
ap.add_argument('--pocket-front', type=float, default=None, help='front edge of the pocket (m from robot centre)')
ap.add_argument('--only-capture', action='store_true')
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': False})

import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

import ball_hold  # noqa: E402
import fast_robot  # noqa: E402
from field_builder import _material, add_ball, build_field  # noqa: E402

if args.max_force:
    ball_hold.MAX_FORCE = args.max_force
if args.k:
    ball_hold.K = args.k
if args.c:
    ball_hold.C = args.c
if args.pocket_front:
    ball_hold.POCKET_X = (ball_hold.POCKET_X[0], args.pocket_front)

# (name, seconds, vx, vy, wz) in the robot frame
PHASES = [
    ('settle', 1.0, 0.0, 0.0, 0.0),
    ('dribble 1.5 m/s', 2.5, 1.5, 0.0, 0.0),
    ('dribble 3 m/s', 2.0, 3.0, 0.0, 0.0),
    ('curve 2 m/s, 1.5 rad/s', 2.0, 2.0, 0.0, 1.5),
    ('sharp stop', 1.5, 0.0, 0.0, 0.0),
    ('back up 1 m/s', 2.0, -1.0, 0.0, 0.0),
    ('strafe 1.5 m/s', 2.0, 0.0, 1.5, 0.0),
    ('turn in place 3 rad/s', 2.0, 0.0, 0.0, 3.0),
    ('turn in place 6 rad/s', 2.0, 0.0, 0.0, 6.0),
]

omni.usd.get_context().new_stage()
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
scene = UsdPhysics.Scene.Define(stage, '/World/physics')
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
px.CreateTimeStepsPerSecondAttr(args.hz)
px.CreateEnableGPUDynamicsAttr(False)
px.CreateSolverTypeAttr('TGS')
px.CreateEnableCCDAttr(True)
build_field(stage)
UsdLux.DistantLight.Define(stage, '/World/sun').CreateIntensityAttr(1500)
UsdLux.DomeLight.Define(stage, '/World/sky').CreateIntensityAttr(450)
x0, y0 = -8.0, -3.0
add_ball(stage, pos=(x0 + ball_hold.HOLD_DIST, y0))
PhysxSchema.PhysxRigidBodyAPI(stage.GetPrimAtPath('/World/ball')).CreateEnableCCDAttr(True)
robot_usd = (HERE / 'assets' / f'{args.model}.usdpath').read_text().strip()
fast_robot.spawn(stage, '/World/robot', robot_usd, x0, y0, 0.0,
                 _material(stage, '/World/robot_body_physics', 0.3, 0.3, 0.3))
app.update()
fast_robot.disable_asset_colliders(stage, '/World/robot')
try:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[x0 - 3.0, y0 - 5.0, 4.0], target=[x0 + 2.0, y0 + 1.0, 0.0])
except Exception as e:  # noqa: BLE001
    print('camera view not set:', e)

timeline = omni.timeline.get_timeline_interface()
timeline.set_time_codes_per_second(args.frame_rate)
timeline.set_target_framerate(args.frame_rate)
import carb  # noqa: E402
carb.settings.get_settings().set('/app/runLoops/main/rateLimitEnabled', False)
carb.settings.get_settings().set('/app/player/useFixedTimeStepping', True)   # one frame = 1/frame_rate of sim time
import omni.physics.tensors as tensors  # noqa: E402
from omni.physx import get_physx_interface  # noqa: E402

timeline.play()
get_physx_interface().force_load_physics_from_usd()
for _ in range(3):
    app.update()
sv = tensors.create_simulation_view('numpy', stage_id=omni.usd.get_context().get_stage_id())
rview = sv.create_rigid_body_view(['/World/robot'])
bview = sv.create_rigid_body_view(['/World/ball'])
drv = fast_robot.HolonomicDriver(rview, 1)
hold = ball_hold.BallHold(rview, bview, 1)
sub = get_physx_interface().subscribe_physics_on_step_events(hold.pre_step, True, 0)
drive_sub = get_physx_interface().subscribe_physics_on_step_events(drv.step, True, 1)

dt = 1.0 / args.frame_rate
results = []
for name, secs, vx, vy, wz in ([] if args.only_capture else PHASES):
    drv.set_cmd(0, vx, vy, wz)
    frames = int(secs * args.frame_rate)
    held = 0
    worst = 0.0
    for _ in range(frames):
        app.update()
        held += bool(hold.held[0])
        tf = rview.get_transforms()[0]
        b = bview.get_transforms()[0]
        yaw = math.atan2(2 * (tf[6] * tf[5] + tf[3] * tf[4]), 1 - 2 * (tf[4] ** 2 + tf[5] ** 2))
        hx, hy = tf[0] + ball_hold.HOLD_DIST * math.cos(yaw), tf[1] + ball_hold.HOLD_DIST * math.sin(yaw)
        worst = max(worst, math.hypot(b[0] - hx, b[1] - hy))
    off = math.hypot(b[0] - hx, b[1] - hy)
    r = {'phase': name, 'held_pct': round(100.0 * held / frames, 1),
         'end_offset_m': round(off, 3), 'worst_offset_m': round(worst, 3)}
    results.append(r)
    print('HOLD', json.dumps(r, ensure_ascii=False), flush=True)
    if off > 0.5:   # lost: put the ball back for the next phase
        bview.set_transforms(np.array([[hx, hy, 0.11, 0, 0, 0, 1]], np.float32), np.array([0], np.int32))
        bview.set_velocities(np.zeros((1, 6), np.float32), np.array([0], np.int32))
        drv.set_cmd(0, 0, 0, 0)
        for _ in range(int(0.5 * args.frame_rate)):
                app.update()


def pose2():
    tf = rview.get_transforms()[0]
    yaw = math.atan2(2 * (tf[6] * tf[5] + tf[3] * tf[4]), 1 - 2 * (tf[4] ** 2 + tf[5] ** 2))
    return tf, yaw


# Capture: ball at rest 1.2 m ahead, robot drives at it, then stops. 'ballget' uses the
# legacy ball-get speed law v = min(2, 2 * (distance + 0.3)) (move.cpp, moveto_forballget).
captures = []
for mode in ('0.5 m/s', '1.0 m/s', '1.5 m/s', 'ballget law'):
    drv.set_cmd(0, 0, 0, 0)
    for _ in range(int(0.7 * args.frame_rate)):
        app.update()
    tf, yaw = pose2()
    bx, by = tf[0] + 1.2 * math.cos(yaw), tf[1] + 1.2 * math.sin(yaw)
    bview.set_transforms(np.array([[bx, by, 0.11, 0, 0, 0, 1]], np.float32), np.array([0], np.int32))
    bview.set_velocities(np.zeros((1, 6), np.float32), np.array([0], np.int32))
    held_frames = 0
    min_d = 9.0
    for k in range(int(3.0 * args.frame_rate)):
        tf, yaw = pose2()
        b = bview.get_transforms()[0]
        d = math.hypot(b[0] - tf[0], b[1] - tf[1])
        min_d = min(min_d, d)
        if k < 2.0 * args.frame_rate and not hold.held[0]:
            v = min(2.0, 2.0 * (d + 0.3)) if mode == 'ballget law' else float(mode.split()[0])
            ang = math.atan2(b[1] - tf[1], b[0] - tf[0]) - yaw
            drv.set_cmd(0, v * math.cos(ang), v * math.sin(ang), 4.0 * math.atan2(math.sin(ang), math.cos(ang)))
        else:
            drv.set_cmd(0, 0, 0, 0)
        app.update()
        held_frames += bool(hold.held[0])
    r = {'capture': mode, 'held_at_end': bool(hold.held[0]), 'held_pct': round(100.0 * held_frames / (3.0 * args.frame_rate), 1),
         'closest_m': round(min_d, 3)}
    captures.append(r)
    print('CAPTURE', json.dumps(r), flush=True)
print('HOLD_RESULT', json.dumps({'max_force': ball_hold.MAX_FORCE, 'k': ball_hold.K, 'c': ball_hold.C,
                                 'pocket': ball_hold.POCKET_X, 'phases': results, 'captures': captures},
                                ensure_ascii=False), flush=True)
timeline.stop()
app.close()
