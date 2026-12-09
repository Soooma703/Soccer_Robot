"""Ball holding by the front fingers, approximated with forces (no finger joints).

The real robot pulls the ball into its mouth with two driven finger wheels on the
upper half of the ball (Hibikino-Musashi ball handling papers, JSME ROBOMECH 2017
2P1-K09). Here each robot that has the ball inside its mouth pocket pulls it toward
the hold point with a spring-damper force, capped at MAX_FORCE. Because the force is
capped, the ball comes loose on hard turns, sudden stops or when another robot
fights for it, like the real mechanism. A capped torque spins the ball toward
rolling without slip with the robot's motion at the hold point, which is what the
finger wheel kinematics in that paper aim for.

Runs in a physics pre-step callback, so the force is applied on every physics step
(the frame loop is slower than physics). Values are provisional until measured on
the real robot.
"""
import math
import time

import numpy as np

HOLD_DIST = 0.285        # hold point: ball centre ahead of the robot centre (m)
BALL_R = 0.11
# mouth pocket in the robot frame: where the fingers can reach the ball
POCKET_X = (0.17, 0.42)
POCKET_Y = 0.13
POCKET_Z = 0.20          # ball centre height above which the fingers miss it
K = 150.0                # N/m pull toward the hold point
C = 16.0                 # N s/m (about critical for a 0.43 kg ball)
MAX_FORCE = 6.0          # N, grip limit: about 1.4 g of lateral acceleration on the ball
K_SPIN = 0.02            # N m s, torque per rad/s of spin error
MAX_TORQUE = 0.05        # N m
HELD_TOL = 0.06          # within this of the hold point the ball sensor reports "held"
KICK_COOLDOWN = 0.3      # s without pulling after a kick


class BallHold:
    def __init__(self, robot_view, ball_view, n):
        self.robots = robot_view
        self.ball = ball_view
        self.n = n
        self.held = np.zeros(n, bool)
        self.cooldown = np.zeros(n)
        self.idx = np.array([0], np.int32)
        self.cost = 0.0   # seconds spent in pre_step since last reset (profiling)

    def kicked(self, i):
        self.cooldown[i] = KICK_COOLDOWN

    def pre_step(self, dt):
        t0 = time.perf_counter()
        self._pre_step(dt)
        self.cost += time.perf_counter() - t0

    def _pre_step(self, dt):
        tf = self.robots.get_transforms()
        rv = self.robots.get_velocities()
        b = self.ball.get_transforms()[0]
        bv = self.ball.get_velocities()[0]
        self.cooldown = np.maximum(0.0, self.cooldown - dt)
        f_tot = np.zeros(3)
        t_tot = np.zeros(3)
        for i in range(self.n):
            q = tf[i, 3:7]
            yaw = math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = b[0] - tf[i, 0], b[1] - tf[i, 1]
            lx, ly = c * dx + s * dy, -s * dx + c * dy
            in_pocket = (POCKET_X[0] < lx < POCKET_X[1] and abs(ly) < POCKET_Y and b[2] < POCKET_Z)
            self.held[i] = in_pocket and math.hypot(lx - HOLD_DIST, ly) < HELD_TOL
            if not in_pocket or self.cooldown[i] > 0:
                continue
            hx, hy = tf[i, 0] + HOLD_DIST * c, tf[i, 1] + HOLD_DIST * s
            wz = rv[i, 5]
            # velocity of the hold point (robot linear velocity + yaw rate x lever arm)
            px_v = rv[i, 0] - wz * HOLD_DIST * s
            py_v = rv[i, 1] + wz * HOLD_DIST * c
            f = np.array([K * (hx - b[0]) + C * (px_v - bv[0]),
                          K * (hy - b[1]) + C * (py_v - bv[1]), 0.0])
            m = np.linalg.norm(f)
            if m > MAX_FORCE:
                f *= MAX_FORCE / m
            f_tot += f
            # spin toward rolling with the hold point's motion: w = z x v / r
            w_target = np.array([-py_v / BALL_R, px_v / BALL_R, 0.0])
            tq = K_SPIN * (w_target - bv[3:6])
            tq[2] = 0.0
            tm = np.linalg.norm(tq)
            if tm > MAX_TORQUE:
                tq *= MAX_TORQUE / tm
            t_tot += tq
        if f_tot.any() or t_tot.any():
            self.ball.apply_forces_and_torques_at_position(
                f_tot[None].astype(np.float32), t_tot[None].astype(np.float32), None, self.idx, True)
