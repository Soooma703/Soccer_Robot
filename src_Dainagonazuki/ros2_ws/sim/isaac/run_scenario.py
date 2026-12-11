"""Play one comparison scenario (sim/scenarios/*.txt) in Isaac Sim and log it.

The same scene as isaac_5v5.py (field_builder, fast_robot, ball_hold, the same
kick), but robots follow the scenario's scripted commands instead of ROS. The
log has the same columns as musashi_arena3d --trace, so
tools/arena3d_scenarios.py --compare logs/scenarios puts MuJoCo and Isaac side by side.

Run in a visible window (one Isaac at a time):
    C:\\isaacsim\\python.bat run_scenario.py --scenario ..\\scenarios\\kick_p3.txt
Output: <ros2_ws>/logs/scenarios/kick_p3_isaac.csv
Not yet run on the PC (written in the cloud next to the MuJoCo arena): check the
first scenario's log before trusting the rest.
"""
import argparse
import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
WS = HERE.parents[1]
sys.path.insert(0, str(HERE))
ap = argparse.ArgumentParser()
ap.add_argument('--scenario', required=True)
ap.add_argument('--hz', type=int, default=120)
ap.add_argument('--frame-rate', type=float, default=30.0)
ap.add_argument('--model', default='musashi_player_cad_rollers_merged')
ap.add_argument('--out', default='')
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': False, 'width': 1280, 'height': 720})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

em = omni.kit.app.get_app().get_extension_manager()
em.set_extension_enabled_immediate('omni.physx.fabric', True)
carb.settings.get_settings().set('/physics/updateToUsd', False)
carb.settings.get_settings().set('/physics/updateVelocitiesToUsd', False)

import fast_robot  # noqa: E402
from ball_hold import HOLD_DIST, BallHold  # noqa: E402
from field_builder import _material, add_ball, build_field  # noqa: E402

KICK_SPEED_PER_POWER = 2.0   # isaac_5v5.py
MAX_LOFT_DEG = 45.0

# ---- scenario
init, cmds, ball0, end_t = {}, [], [0.0, 6.5, 0.11, 0.0, 0.0, 0.0], 5.0
for line in pathlib.Path(args.scenario).read_text().splitlines():
    w = line.split('#', 1)[0].split()
    if not w:
        continue
    if w[0] == 'init':
        init[int(w[1])] = tuple(map(float, w[2:5]))
    elif w[0] == 'ball':
        ball0 = list(map(float, w[1:7]))
    elif w[0] == 'cmd':
        cmds.append((float(w[1]), int(w[2]), float(w[3]), float(w[4]), float(w[5]), int(w[6]), int(w[7])))
    elif w[0] == 'end':
        end_t = float(w[1])
cmds.sort()
names = [f'b{r}' for r in range(1, 6)] + [f'm{r}' for r in range(1, 6)]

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
px.CreateBroadphaseTypeAttr('MBP')
px.CreateSolverTypeAttr('TGS')
px.CreateEnableCCDAttr(True)
dims = build_field(stage)
UsdLux.DistantLight.Define(stage, '/World/sun').CreateIntensityAttr(1500)
UsdLux.DomeLight.Define(stage, '/World/sky').CreateIntensityAttr(450)
ball = add_ball(stage, pos=(ball0[0], ball0[1]))
PhysxSchema.PhysxRigidBodyAPI(ball.GetPrim()).CreateEnableCCDAttr(True)
body_mat = _material(stage, '/World/robot_body_physics', 0.3, 0.3, 0.3)
robot_usd = (HERE / 'assets' / f'{args.model}.usdpath').read_text().strip()
paths = []
for i, nm in enumerate(names):
    x, y, yaw = init.get(i, (30.0 + 2.0 * i, 30.0, 0.0))
    if i not in init:   # parked robots: inside the boards, far corner, out of the way
        x, y, yaw = -12.0 + 1.0 * i, -8.0, 0.0
    p = f'/World/{nm}'
    fast_robot.spawn(stage, p, robot_usd, x, y, yaw, body_mat)
    paths.append(p)
app.update()
for p in paths:
    fast_robot.disable_asset_colliders(stage, p)

timeline = omni.timeline.get_timeline_interface()
timeline.set_time_codes_per_second(args.frame_rate)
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
robot_view = sim_view.create_rigid_body_view(paths)
ball_view = sim_view.create_rigid_body_view(['/World/ball'])
drv = fast_robot.HolonomicDriver(robot_view, robot_view.count)
hold = BallHold(robot_view, ball_view, robot_view.count)
sim = {'t': 0.0}
subs = [get_physx_interface().subscribe_physics_step_events(lambda dt: sim.__setitem__('t', sim['t'] + dt)),
        get_physx_interface().subscribe_physics_on_step_events(hold.pre_step, True, 0),
        get_physx_interface().subscribe_physics_on_step_events(drv.step, True, 1)]
idx0 = np.array([0], np.int32)
ball_view.set_transforms(np.array([[ball0[0], ball0[1], ball0[2], 0, 0, 0, 1]], np.float32), idx0)
ball_view.set_velocities(np.array([[ball0[3], ball0[4], ball0[5], 0, 0, 0]], np.float32), idx0)


def yaw_of(q):
    return math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))


out = pathlib.Path(args.out) if args.out else WS / 'logs' / 'scenarios' / (pathlib.Path(args.scenario).stem + '_isaac.csv')
out.parent.mkdir(parents=True, exist_ok=True)
f = open(out, 'w')
cols = ['t', 'bx', 'by', 'bz', 'bqw', 'bqx', 'bqy', 'bqz', 'held']
for nm in names:
    cols += [f'{nm}_{k}' for k in ('x', 'y', 'yaw', 'role', 'act', 'tx', 'ty', 'kick', 'cvx', 'cvy', 'cwz')]
f.write(','.join(cols) + '\n')
kick = [0] * len(names)
height = [1] * len(names)
ci = 0
while app.is_running() and sim['t'] <= end_t:
    t = sim['t']
    while ci < len(cmds) and cmds[ci][0] <= t + 1e-9:
        ct, r, vx, vy, wz, kp, kh = cmds[ci]
        drv.set_cmd(r, vx, vy, wz)
        kick[r], height[r] = kp, kh
        ci += 1
    tf = robot_view.get_transforms()
    btf = ball_view.get_transforms()[0]
    for i in range(len(names)):
        if kick[i] > 0:
            if hold.held[i]:
                yaw = yaw_of(tf[i, 3:7])
                c, s = math.cos(yaw), math.sin(yaw)
                loft = math.radians(MAX_LOFT_DEG * max(0.0, min(7.0, height[i] - 1.0)) / 7.0)
                speed = KICK_SPEED_PER_POWER * kick[i]
                vx, vy, _ = drv.vel[i]
                vel = [c * vx - s * vy + speed * math.cos(loft) * c, s * vx + c * vy + speed * math.cos(loft) * s,
                       speed * math.sin(loft)]
                ball_view.set_transforms(np.array([[tf[i, 0] + (HOLD_DIST + 0.01) * c, tf[i, 1] + (HOLD_DIST + 0.01) * s,
                                                    max(0.11, float(btf[2])), 0, 0, 0, 1]], np.float32), idx0)
                ball_view.set_velocities(np.array([[*vel, 0, 0, 0]], np.float32), idx0)
                hold.kicked(i)
            kick[i] = 0
    held = int(np.argmax(hold.held)) if hold.held.any() else -1
    q = btf[3:7]   # x y z w
    row = [t, btf[0], btf[1], btf[2], q[3], q[0], q[1], q[2], held]
    for i in range(len(names)):
        row += [tf[i, 0], tf[i, 1], yaw_of(tf[i, 3:7]), 0, 0, 0, 0, kick[i], *map(float, drv.cmd[i])]
    f.write(','.join(f'{v:.4f}' if isinstance(v, float) or isinstance(v, np.floating) else str(v) for v in row) + '\n')
    app.update()
f.close()
print('wrote', out, flush=True)
timeline.stop()
app.close()
