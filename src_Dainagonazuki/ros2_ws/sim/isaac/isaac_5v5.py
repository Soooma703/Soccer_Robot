"""5v5 in Isaac Sim, speaking the same ROS 2 topics as musashi_sim_support/mock_sim.

Run in a visible window (bundled ROS 2 Humble, Fast DDS):
    isaac_python_humble.bat isaac_5v5.py [--robots-per-team 5] [--frame-rate 40] [--venue full|stands|off]

Then in WSL: ros2 launch musashi_bringup sim_two_teams.launch.py (without mock_sim).

Publishes  /clock, /ground_truth (PoseArray: ball, blue 1..5, magenta 1..5; the
           ball's position.z is its height), /<team>/robot<N>/odom, .../ball_sensor
Subscribes /sim/cmd_all (every robot's cmd_vel, base_link frame, bundled by cmd_mux in WSL), /<team>/robot<N>/kick ([power 1-5, height 1-8])

Robots: CAD looks, one rigid body each (fast_robot.py). Ball: full 3D rigid body.
Ball holding is approximated with capped forces (ball_hold.py), so the ball can come
loose on hard turns or in a duel. A kick launches a held ball with speed 2 m/s per
power step and an elevation from the height setting (provisional mapping, no
real-kicker data).
"""
import argparse
import math
import pathlib
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

ap = argparse.ArgumentParser()
ap.add_argument('--robots-per-team', type=int, default=5)
ap.add_argument('--teams', default='blue,magenta')
ap.add_argument('--hz', type=int, default=120)
ap.add_argument('--frame-rate', type=float, default=40.0)
ap.add_argument('--model', default='musashi_player_cad_rollers_merged')
# which tactics each team runs, for the coloured marker on top of every robot
ap.add_argument('--strategies', default='blue=v1,magenta=v2')
# spectator stands around the field (looks only, no physics): full = stands + people, stands = no people
ap.add_argument('--venue', choices=['full', 'stands', 'off'], default='full')
ap.add_argument('--crowd', type=float, default=0.65, help='share of seats with a spectator (0-1)')
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': False, 'width': 1600, 'height': 900})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

em = omni.kit.app.get_app().get_extension_manager()
em.set_extension_enabled_immediate('omni.physx.fabric', True)
em.set_extension_enabled_immediate('isaacsim.ros2.bridge', True)
carb.settings.get_settings().set('/physics/updateToUsd', False)
carb.settings.get_settings().set('/physics/updateVelocitiesToUsd', False)

import rclpy  # noqa: E402
from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import Pose, PoseArray  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import Range  # noqa: E402
from std_msgs.msg import Float32MultiArray, String  # noqa: E402

import fast_robot  # noqa: E402
from ball_hold import HOLD_DIST, BallHold  # noqa: E402
from field_builder import _material, add_ball, build_field  # noqa: E402
from venue_builder import build_venue  # noqa: E402

KICK_SPEED_PER_POWER = 2.0
MAX_LOFT_DEG = 45.0      # height 8 -> 45 deg, height 1 -> along the ground (provisional)

teams = args.teams.split(',')
n = args.robots_per_team
robot_usd = (HERE / 'assets' / f'{args.model}.usdpath').read_text().strip()


def start_positions(team, length=22.0):
    side = -1.0 if team == 'blue' else 1.0
    out = []
    for rid in range(1, n + 1):
        if rid == 1:
            x, y = side * (length / 2.0 - 0.5), 0.0
        else:
            x = side * (1.5 + 1.2 * ((rid - 2) // 2))
            y = 2.0 * (1 if rid % 2 else -1)
        out.append((x, y, 0.0 if team == 'blue' else math.pi))
    return out


# ---- scene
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
build_venue(stage, dims, mode=args.venue, crowd=args.crowd)
UsdLux.DistantLight.Define(stage, '/World/sun').CreateIntensityAttr(1500)
UsdLux.DomeLight.Define(stage, '/World/sky').CreateIntensityAttr(450)
ball = add_ball(stage, pos=(0.0, 0.0))
PhysxSchema.PhysxRigidBodyAPI(ball.GetPrim()).CreateEnableCCDAttr(True)
body_mat = _material(stage, '/World/robot_body_physics', 0.3, 0.3, 0.3)

robots = []   # (team, rid, path)
for team in teams:
    for rid, (x, y, yaw) in enumerate(start_positions(team, dims['length']), start=1):
        path = f'/World/{team}/robot{rid}'
        fast_robot.spawn(stage, path, robot_usd, x, y, yaw, body_mat)
        robots.append((team, rid, path))
app.update()
for _, _, p in robots:
    fast_robot.disable_asset_colliders(stage, p)

# Markers on top of each robot (visual only, no collision), so Ver1 and Ver2 can
# be told apart at a glance: a disc in the tactics version's colour, on a wider
# ring in the team colour. The CAD body keeps its own look.
VERSION_COLOURS = {'v1': Gf.Vec3f(1.0, 0.55, 0.0), 'v2': Gf.Vec3f(0.1, 0.85, 0.2)}   # orange, green
TEAM_COLOURS = {'blue': Gf.Vec3f(0.1, 0.35, 1.0), 'magenta': Gf.Vec3f(0.95, 0.1, 0.75)}
strategy_of = dict(kv.split('=') for kv in args.strategies.split(',') if '=' in kv)
bbox = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
for team, rid, p in robots:
    rng = bbox.ComputeUntransformedBound(stage.GetPrimAtPath(p + '/visual')).ComputeAlignedRange()
    top = rng.GetMax()[2] if not rng.IsEmpty() else 0.75
    ring = UsdGeom.Cylinder.Define(stage, p + '/team_ring')
    ring.CreateRadiusAttr(0.10)
    ring.CreateHeightAttr(0.015)
    ring.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, top + 0.01))
    ring.CreateDisplayColorAttr([TEAM_COLOURS.get(team, Gf.Vec3f(0.5, 0.5, 0.5))])
    disc = UsdGeom.Cylinder.Define(stage, p + '/version_disc')
    disc.CreateRadiusAttr(0.06)
    disc.CreateHeightAttr(0.02)
    disc.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, top + 0.025))
    disc.CreateDisplayColorAttr([VERSION_COLOURS.get(strategy_of.get(team, ''), Gf.Vec3f(0.8, 0.8, 0.8))])
print('markers: ' + ', '.join(f'{t}={strategy_of.get(t, "?")}' for t in teams)
      + '  (orange disc = Ver1, green disc = Ver2; ring = team colour)', flush=True)

try:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[0.0, -15.0, 11.0], target=[0.0, 0.0, 0.0])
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
sim_view = tensors.create_simulation_view('numpy', stage_id=omni.usd.get_context().get_stage_id())
robot_view = sim_view.create_rigid_body_view([p for _, _, p in robots])
ball_view = sim_view.create_rigid_body_view(['/World/ball'])
drv = fast_robot.HolonomicDriver(robot_view, robot_view.count)
sim = {'t': 0.0}


def on_step(step_dt):
    sim['t'] += step_dt


step_sub = get_physx_interface().subscribe_physics_step_events(on_step)
hold = BallHold(robot_view, ball_view, robot_view.count)
hold_sub = get_physx_interface().subscribe_physics_on_step_events(hold.pre_step, True, 0)
# set body velocities before every physics step (once per frame lets wheel friction slow them in between)
drive_sub = get_physx_interface().subscribe_physics_on_step_events(drv.step, True, 1)

# ---- ROS
rclpy.init()
node = rclpy.create_node('isaac_5v5')
clock_pub = node.create_publisher(Clock, '/clock', 10)
# 'GOAL <scoring team> <blue score> <magenta score>' after a goal; tools/auto_referee.py
# (WSL) turns it into STOP / KICKOFF / START for the behaviour nodes.
event_pub = node.create_publisher(String, '/sim/event', 10)
score = {t: 0 for t in teams}
start_poses = [start_positions(team, dims['length'])[rid - 1] for team, rid, _ in robots]


def reset_kickoff():
    """Robots back to their start positions, ball to the centre spot, everything at rest."""
    tf0 = robot_view.get_transforms()
    poses = np.array([[x, y, Z0[0][i] if Z0[0] is not None else tf0[i, 2], 0, 0, math.sin(yaw / 2), math.cos(yaw / 2)]
                      for i, (x, y, yaw) in enumerate(start_poses)], np.float32)
    idx = np.arange(len(robots), dtype=np.int32)
    drv.cmd[:] = 0.0
    drv.vel[:] = 0.0
    robot_view.set_transforms(poses, idx)
    robot_view.set_velocities(np.zeros((len(robots), 6), np.float32), idx)
    ball_view.set_transforms(np.array([[0, 0, 0.11, 0, 0, 0, 1]], np.float32), np.array([0], np.int32))
    ball_view.set_velocities(np.zeros((1, 6), np.float32), np.array([0], np.int32))
gt_pub = node.create_publisher(PoseArray, '/ground_truth', qos_profile_sensor_data)
kicks = [None] * len(robots)
odom_pubs, range_pubs = [], []
odom_state = np.zeros((len(robots), 3))   # integrated from the commanded body velocity, like wheel odometry


CB_COUNT = [0]   # callbacks handled (diagnostics)


def on_cmd_all(msg):
    """/sim/cmd_all from cmd_mux (WSL): vx, vy, wz per robot, blue 1..n then magenta 1..n."""
    CB_COUNT[0] += 1
    d = msg.data
    for i, (team, rid, _) in enumerate(robots):
        k = 3 * (order0[team] * per_team + rid - 1)
        if k + 2 < len(d):
            drv.set_cmd(i, d[k], d[k + 1], d[k + 2])


def make_kick_cb(i):
    def cb(msg):
        CB_COUNT[0] += 1
        if len(msg.data) >= 1 and msg.data[0] > 0:
            kicks[i] = (float(msg.data[0]), float(msg.data[1]) if len(msg.data) > 1 else 1.0)
    return cb


order0 = {'blue': 0, 'magenta': 1}
per_team = n
node.create_subscription(Float32MultiArray, '/sim/cmd_all', on_cmd_all, 10)
for i, (team, rid, _) in enumerate(robots):
    ns = f'/{team}/robot{rid}'
    node.create_subscription(Float32MultiArray, f'{ns}/kick', make_kick_cb(i), 10)
    odom_pubs.append(node.create_publisher(Odometry, f'{ns}/odom', qos_profile_sensor_data))
    range_pubs.append(node.create_publisher(Range, f'{ns}/ball_sensor', qos_profile_sensor_data))
node.get_logger().info(f'isaac_5v5: {len(robots)} robots, physics {args.hz} Hz, {args.frame_rate} frames/s')

# Receive commands on a background thread. (Before: one spin_once per frame handled one
# message, so with 10 robots the cmd_vel queues backed up and commands arrived late or were
# dropped; the robots crawled and circled. The commands now also come bundled in one topic.) The callbacks only store values, and the
# thread sleeps in the DDS wait (no GIL held), so the frame loop does not pay for it.
import threading  # noqa: E402

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
ros_exec = SingleThreadedExecutor()
ros_exec.add_node(node)
threading.Thread(target=ros_exec.spin, daemon=True).start()


def stamp(t):
    s = int(t)
    return Time(sec=s, nanosec=int((t - s) * 1e9))


def yaw_of(q):  # q = x y z w
    return math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))


frame_dt = 1.0 / args.frame_rate
order = {t: k for k, t in enumerate(['blue', 'magenta'])}
perf = {'t0': time.perf_counter(), 'sim0': 0.0, 'frames': 0, 'ros': 0.0, 'update': 0.0}
Z0 = [None]   # standing height of each robot, taken on the first frame
while app.is_running():
    t_a = time.perf_counter()

    tf = robot_view.get_transforms()
    if Z0[0] is None:
        Z0[0] = tf[:, 2].copy()
    # Safety net (roll/pitch/height are locked in fast_robot.py): a robot that is tilted
    # more than 20 deg or lifted 5 cm is put back upright where it stands.
    tilt = 1 - 2 * (tf[:, 3] ** 2 + tf[:, 4] ** 2)          # cos(tilt) from quat x, y
    bad = np.where((tilt < math.cos(math.radians(20))) | (np.abs(tf[:, 2] - Z0[0]) > 0.05))[0]
    if len(bad):
        fix = tf[bad].copy()
        for j, i in enumerate(bad):
            yaw = yaw_of(tf[i, 3:7])
            fix[j, 2] = Z0[0][i]
            fix[j, 3:7] = (0, 0, math.sin(yaw / 2), math.cos(yaw / 2))
        robot_view.set_transforms(fix, bad.astype(np.int32))
        robot_view.set_velocities(np.zeros((len(bad), 6), np.float32), bad.astype(np.int32))
        node.get_logger().warn(f'righted robots {[robots[i][0] + str(robots[i][1]) for i in bad]}')
        tf = robot_view.get_transforms()
    btf = ball_view.get_transforms()[0]
    bvel = ball_view.get_velocities()[0]
    t = sim['t']
    st = stamp(t)
    gt = PoseArray()
    gt.header.stamp = st
    gt.header.frame_id = 'map'
    bp = Pose()
    bp.position.x, bp.position.y, bp.position.z = float(btf[0]), float(btf[1]), float(btf[2])
    bp.orientation.w = 1.0
    slots = [Pose() for _ in range(2 * n)]
    ball_set = None
    for i, (team, rid, _) in enumerate(robots):
        x, y = float(tf[i, 0]), float(tf[i, 1])
        yaw = yaw_of(tf[i, 3:7])
        c, s = math.cos(yaw), math.sin(yaw)
        p = Pose()
        p.position.x, p.position.y = x, y
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        if team in order:
            slots[order[team] * n + rid - 1] = p
        # the ball is pulled into the mouth by ball_hold (forces); the kicker is an impulse
        held = bool(hold.held[i])
        if held and kicks[i] and ball_set is None:
            power, height = kicks[i]
            loft = math.radians(MAX_LOFT_DEG * max(0.0, min(7.0, height - 1.0)) / 7.0)
            speed = KICK_SPEED_PER_POWER * power
            vx, vy, _ = drv.vel[i]
            vel = [c * vx - s * vy + speed * math.cos(loft) * c,
                   s * vx + c * vy + speed * math.cos(loft) * s, speed * math.sin(loft)]
            ball_set = (x + (HOLD_DIST + 0.01) * c, y + (HOLD_DIST + 0.01) * s, vel)
            hold.kicked(i)
            event_pub.publish(String(data=f'KICK {team} {rid} {power:g} {t:.2f}'))
        elif kicks[i]:
            # the kicker fired with no ball in the mouth (or another kick this frame)
            event_pub.publish(String(data=f'KICK_IGNORED {team} {rid} {kicks[i][0]:g} {t:.2f}'))
        kicks[i] = None
        # odometry from the commanded body velocity
        vx, vy, wz = drv.vel[i]
        oc, os_ = math.cos(odom_state[i, 2]), math.sin(odom_state[i, 2])
        odom_state[i, 0] += (oc * vx - os_ * vy) * frame_dt
        odom_state[i, 1] += (os_ * vx + oc * vy) * frame_dt
        odom_state[i, 2] += wz * frame_dt
        o = Odometry()
        o.header.stamp = st
        o.header.frame_id = f'{team}/robot{rid}/odom'
        o.child_frame_id = f'{team}/robot{rid}/base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = float(odom_state[i, 0]), float(odom_state[i, 1])
        o.pose.pose.orientation.z = math.sin(odom_state[i, 2] / 2)
        o.pose.pose.orientation.w = math.cos(odom_state[i, 2] / 2)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = float(vx), float(vy), float(wz)
        odom_pubs[i].publish(o)
        rg = Range()
        rg.header.stamp = st
        rg.min_range, rg.max_range = 0.0, 0.3
        rg.range = 0.05 if held else math.inf
        range_pubs[i].publish(rg)
    if ball_set is not None:
        hx, hy, vel = ball_set
        ball_view.set_transforms(np.array([[hx, hy, max(0.11, float(btf[2])), 0, 0, 0, 1]], np.float32),
                                 np.array([0], np.int32))
        ball_view.set_velocities(np.array([[*vel, 0, 0, 0]], np.float32), np.array([0], np.int32))
    # goal: ball completely over the goal line between the posts and under the bar
    if (abs(btf[0]) > dims['length'] / 2 + 0.11 and abs(btf[1]) < dims['goal_width'] / 2
            and btf[2] < 1.0 and ball_set is None):
        scorer = 'blue' if btf[0] > 0 else 'magenta'     # blue attacks +x
        if scorer in score:
            score[scorer] += 1
        reset_kickoff()
        msg = f'GOAL {scorer} {score.get("blue", 0)} {score.get("magenta", 0)}'
        event_pub.publish(String(data=msg))
        node.get_logger().info(msg + ' -> kick-off positions')
    # out of the field (beyond the 1 m safety zone): back to the centre spot
    elif abs(btf[0]) > dims['length'] / 2 + 1.0 or abs(btf[1]) > dims['width'] / 2 + 1.0:
        ball_view.set_transforms(np.array([[0, 0, 0.11, 0, 0, 0, 1]], np.float32), np.array([0], np.int32))
        ball_view.set_velocities(np.zeros((1, 6), np.float32), np.array([0], np.int32))
    gt.poses = [bp] + slots
    gt_pub.publish(gt)
    clock_pub.publish(Clock(clock=st))
    t_b = time.perf_counter()
    app.update()
    t_c = time.perf_counter()
    perf['ros'] += t_b - t_a
    perf['update'] += t_c - t_b
    perf['frames'] += 1
    if t_c - perf['t0'] >= 5.0:
        wall = t_c - perf['t0']
        f = perf['frames']
        node.get_logger().info(
            f'FPS {f / wall:.1f}  real-time factor {(sim["t"] - perf["sim0"]) / wall:.2f}  '
            f'per frame: ROS+control {1000 * perf["ros"] / f:.1f} ms, '
            f'physics+render {1000 * perf["update"] / f:.1f} ms, hold {1000 * hold.cost / max(1, f):.1f} ms')
        perf.update(t0=t_c, sim0=sim['t'], frames=0, ros=0.0, update=0.0)
        hold.cost = 0.0

ros_exec.shutdown(timeout_sec=1.0)
node.destroy_node()
rclpy.try_shutdown()
timeline.stop()
app.close()
