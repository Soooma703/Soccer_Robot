# Copyright 2026 Hibikino-Musashi
# SPDX-License-Identifier: MIT
"""mock_sim: a tiny kinematic stand-in for Isaac Sim, for integration tests.

Not a simulator to play with: no collisions between robots, a point ball with
friction, kicks as an instant velocity. It speaks exactly the Isaac Sim
interface so the launch files and nodes can be checked without a GPU:

  in  (per robot /<team>/robot<N>/): cmd_vel, kick
  out (per robot):                    odom, ball_sensor
  out (global):                       /clock, /ground_truth (truth_perception layout)

Run it with use_sim_time:=false; it publishes /clock itself.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose, PoseArray, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Range
from std_msgs.msg import Float32MultiArray

HOLD_DIST = 0.285      # ball_hold_link, metres in front of the robot centre
HOLD_TOL = 0.12
BALL_FRICTION = 0.6    # m/s^2 rolling deceleration
KICK_SPEED_PER_POWER = 2.0


class Robot:

    def __init__(self, team, rid, x, y, yaw):
        self.team, self.rid = team, rid
        self.x, self.y, self.yaw = x, y, yaw
        self.cmd = Twist()
        self.kick = None
        self.odom = [0.0, 0.0, 0.0]


def start_positions(team, n, length):
    """Own half, goalie (id 1) on the goal line, others spread out."""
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


class MockSim(Node):

    def __init__(self):
        super().__init__('mock_sim')
        self.teams = list(self.declare_parameter('teams', ['blue', 'magenta']).value)
        self.n = int(self.declare_parameter('robots_per_team', 5).value)
        self.rate = float(self.declare_parameter('rate_hz', 50.0).value)
        self.length = float(self.declare_parameter('field_length', 22.0).value)
        self.width = float(self.declare_parameter('field_width', 14.0).value)
        self.t = 0.0
        self.ball = [0.0, 0.0, 0.0, 0.0]  # x, y, vx, vy
        self.robots = []
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.gt_pub = self.create_publisher(PoseArray, '/ground_truth', qos_profile_sensor_data)
        self.pubs = {}
        for team in ['blue', 'magenta']:
            if team not in self.teams:
                continue
            for rid, (x, y, yaw) in enumerate(start_positions(team, self.n, self.length), 1):
                r = Robot(team, rid, x, y, yaw)
                ns = f'/{team}/robot{rid}'
                self.create_subscription(Twist, f'{ns}/cmd_vel',
                                         lambda m, r=r: setattr(r, 'cmd', m), 10)
                self.create_subscription(Float32MultiArray, f'{ns}/kick',
                                         lambda m, r=r: setattr(r, 'kick', list(m.data)), 10)
                self.pubs[(team, rid)] = (
                    self.create_publisher(Odometry, f'{ns}/odom', qos_profile_sensor_data),
                    self.create_publisher(Range, f'{ns}/ball_sensor', qos_profile_sensor_data))
                self.robots.append(r)
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info(f'mock_sim: {len(self.robots)} robots at {self.rate} Hz')

    def stamp(self):
        s = int(self.t)
        return Time(sec=s, nanosec=int((self.t - s) * 1e9))

    def step(self):
        dt = 1.0 / self.rate
        self.t += dt
        bx, by, bvx, bvy = self.ball
        for r in self.robots:
            c, s = math.cos(r.yaw), math.sin(r.yaw)
            vx, vy, wz = r.cmd.linear.x, r.cmd.linear.y, r.cmd.angular.z
            r.x += (c * vx - s * vy) * dt
            r.y += (s * vx + c * vy) * dt
            r.yaw = math.atan2(math.sin(r.yaw + wz * dt), math.cos(r.yaw + wz * dt))
            oc, os_ = math.cos(r.odom[2]), math.sin(r.odom[2])
            r.odom[0] += (oc * vx - os_ * vy) * dt
            r.odom[1] += (os_ * vx + oc * vy) * dt
            r.odom[2] += wz * dt
            # ball in the mouth?
            hx, hy = r.x + HOLD_DIST * c, r.y + HOLD_DIST * s
            held = math.hypot(bx - hx, by - hy) < HOLD_TOL
            if held:
                bx, by, bvx, bvy = hx, hy, c * vx - s * vy, s * vx + c * vy
                if r.kick:
                    speed = KICK_SPEED_PER_POWER * r.kick[0]
                    bvx, bvy = speed * c, speed * s
                    bx, by = hx + 0.05 * c, hy + 0.05 * s
            r.kick = None
            self.publish_robot(r, held)
        # ball rolling
        v = math.hypot(bvx, bvy)
        if v > 0.0:
            nv = max(0.0, v - BALL_FRICTION * dt)
            bvx, bvy = bvx * nv / v, bvy * nv / v
        bx, by = bx + bvx * dt, by + bvy * dt
        if abs(bx) > self.length / 2.0 + 0.5 or abs(by) > self.width / 2.0 + 0.5:
            bx, by, bvx, bvy = 0.0, 0.0, 0.0, 0.0  # out: back to the centre spot
        self.ball = [bx, by, bvx, bvy]
        self.publish_world()

    def publish_robot(self, r, held):
        odom_pub, range_pub = self.pubs[(r.team, r.rid)]
        o = Odometry()
        o.header.stamp = self.stamp()
        o.header.frame_id = f'{r.team}/robot{r.rid}/odom'
        o.child_frame_id = f'{r.team}/robot{r.rid}/base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = r.odom[0], r.odom[1]
        o.pose.pose.orientation.z = math.sin(r.odom[2] / 2.0)
        o.pose.pose.orientation.w = math.cos(r.odom[2] / 2.0)
        o.twist.twist = r.cmd
        odom_pub.publish(o)
        rg = Range()
        rg.header.stamp = o.header.stamp
        rg.min_range, rg.max_range = 0.0, 0.3
        rg.range = 0.05 if held else math.inf
        range_pub.publish(rg)

    def publish_world(self):
        self.clock_pub.publish(Clock(clock=self.stamp()))
        gt = PoseArray()
        gt.header.stamp = self.stamp()
        gt.header.frame_id = 'map'
        b = Pose()
        b.position.x, b.position.y = self.ball[0], self.ball[1]
        b.orientation.w = 1.0
        slots = [Pose() for _ in range(2 * self.n)]  # absent = zero quaternion
        order = ['blue', 'magenta']
        for r in self.robots:
            p = Pose()
            p.position.x, p.position.y = r.x, r.y
            p.orientation.z, p.orientation.w = math.sin(r.yaw / 2.0), math.cos(r.yaw / 2.0)
            slots[order.index(r.team) * self.n + r.rid - 1] = p
        gt.poses = [b] + slots
        self.gt_pub.publish(gt)


def main(args=None):
    rclpy.init(args=args)
    node = MockSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
