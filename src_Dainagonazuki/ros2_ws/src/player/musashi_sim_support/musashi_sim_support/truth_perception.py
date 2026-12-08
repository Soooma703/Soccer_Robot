# Copyright 2026 Hibikino-Musashi
# SPDX-License-Identifier: MIT
"""truth_perception: stand-in for vision_node + localization in the simulator.

Runs once per robot, inside the robot namespace (e.g. /blue/robot2). It reads
the simulator ground truth and publishes what the real perception would:

  vision/ball        musashi_player_msgs/Object2D  (map frame, confidence 0 = not seen)
  vision/obstacles   geometry_msgs/PoseArray       (map frame, other robots in view)
  localization/pose  geometry_msgs/PoseWithCovarianceStamped (map frame)
  tf map -> <prefix>/odom (so that map -> odom -> base_link is complete)

Ground truth layout (one global topic, default /ground_truth, frame "map"):
  poses[0]                      ball
  poses[1 + t*N + (id-1)]       robot `id` of team t, t = index in team_order,
                                N = robots_per_team
A robot that is not on the field is sent with all-zero orientation (w = 0).
"""
import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseArray, Pose, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

from musashi_player_msgs.msg import Object2D


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def present(pose):
    q = pose.orientation
    return (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 1e-6


def robot_index(team_order, robots_per_team, team, robot_id):
    """Index of a robot in the ground-truth PoseArray."""
    return 1 + team_order.index(team) * robots_per_team + (robot_id - 1)


def split_ground_truth(poses, team_order, robots_per_team, team, robot_id):
    """Return (ball, me, others) from the ground-truth poses.

    others are the poses of every other robot on the field, both teams.
    """
    ball = poses[0] if poses else None
    me_idx = robot_index(team_order, robots_per_team, team, robot_id)
    me = poses[me_idx] if me_idx < len(poses) and present(poses[me_idx]) else None
    others = [p for i, p in enumerate(poses[1:], start=1)
              if i != me_idx and present(p)]
    return ball, me, others


def in_view(me, target, view_range):
    """Omni camera: everything within view_range metres is visible."""
    dx = target.position.x - me.position.x
    dy = target.position.y - me.position.y
    return math.hypot(dx, dy) <= view_range


class TruthPerception(Node):

    def __init__(self):
        super().__init__('truth_perception')
        self.team = self.declare_parameter('team', 'blue').value
        self.robot_id = int(self.declare_parameter('robot_id', 1).value)
        self.team_order = list(self.declare_parameter('team_order', ['blue', 'magenta']).value)
        self.robots_per_team = int(self.declare_parameter('robots_per_team', 5).value)
        self.view_range = float(self.declare_parameter('view_range', 8.0).value)
        self.pos_noise = float(self.declare_parameter('position_noise_std', 0.0).value)
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        prefix = self.declare_parameter(
            'frame_prefix', f'{self.team}/robot{self.robot_id}').value
        self.odom_frame = f'{prefix}/odom' if prefix else 'odom'
        gt_topic = self.declare_parameter('ground_truth_topic', '/ground_truth').value

        self.odom = None
        self.last_ball = None  # (t, x, y)
        self.create_subscription(PoseArray, gt_topic, self.on_truth, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.ball_pub = self.create_publisher(Object2D, 'vision/ball', qos_profile_sensor_data)
        self.obs_pub = self.create_publisher(PoseArray, 'vision/obstacles', qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'localization/pose', 10)
        self.tf = TransformBroadcaster(self)
        self.get_logger().info(
            f'truth_perception for {self.team} robot {self.robot_id} from {gt_topic}')

    def on_odom(self, msg):
        self.odom = msg

    def noisy(self, v):
        return v + random.gauss(0.0, self.pos_noise) if self.pos_noise > 0.0 else v

    def on_truth(self, msg):
        ball, me, others = split_ground_truth(
            msg.poses, self.team_order, self.robots_per_team, self.team, self.robot_id)
        if me is None:
            return
        stamp = msg.header.stamp
        now = stamp.sec + stamp.nanosec * 1e-9

        # --- self localisation ---
        loc = PoseWithCovarianceStamped()
        loc.header.stamp = stamp
        loc.header.frame_id = self.map_frame
        loc.pose.pose = me
        loc.pose.covariance[0] = loc.pose.covariance[7] = max(self.pos_noise, 0.01) ** 2
        loc.pose.covariance[35] = 0.01 ** 2
        self.pose_pub.publish(loc)
        self.publish_map_to_odom(me, stamp)

        # --- ball ---
        b = Object2D()
        if ball is not None and in_view(me, ball, self.view_range):
            b.position.position.x = self.noisy(ball.position.x)
            b.position.position.y = self.noisy(ball.position.y)
            b.position.orientation.w = 1.0
            if self.last_ball is not None and now > self.last_ball[0]:
                dt = now - self.last_ball[0]
                b.velocity.linear.x = (ball.position.x - self.last_ball[1]) / dt
                b.velocity.linear.y = (ball.position.y - self.last_ball[2]) / dt
            self.last_ball = (now, ball.position.x, ball.position.y)
            b.confidence = 1.0
            b.time = now
        else:
            self.last_ball = None
            b.confidence = 0.0
        self.ball_pub.publish(b)

        # --- obstacles (all other robots in view) ---
        obs = PoseArray()
        obs.header.stamp = stamp
        obs.header.frame_id = self.map_frame
        for p in others:
            if in_view(me, p, self.view_range):
                q = Pose()
                q.position.x = self.noisy(p.position.x)
                q.position.y = self.noisy(p.position.y)
                q.orientation.w = 1.0
                obs.poses.append(q)
        self.obs_pub.publish(obs)

    def publish_map_to_odom(self, me, stamp):
        """map->odom = map->base_link * inverse(odom->base_link)."""
        if self.odom is None:
            return
        o = self.odom.pose.pose
        yaw_m, yaw_o = yaw_of(me.orientation), yaw_of(o.orientation)
        yaw = yaw_m - yaw_o
        c, s = math.cos(yaw), math.sin(yaw)
        tx = me.position.x - (c * o.position.x - s * o.position.y)
        ty = me.position.y - (s * o.position.x + c * o.position.y)
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.translation.x = tx
        t.transform.translation.y = ty
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = TruthPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
