# Copyright 2026 Hibikino-Musashi
# SPDX-License-Identifier: MIT
"""cmd_mux: bundle every robot's cmd_vel into one message for the simulator.

Isaac Sim receives ROS messages in Python, and each message costs it time on the
frame loop. With 10 robots at 30 Hz that is about 300 cmd_vel messages a second.
This node collects them and publishes /sim/cmd_all (Float32MultiArray) at
`rate_hz`: for robot k in team order (blue 1..n, magenta 1..n) the values
3k..3k+2 are vx, vy, wz in the robot frame, as in cmd_vel. A robot that has sent
nothing within `timeout_s` gets zeros (it stops), like a lost command link.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class CmdMux(Node):

    def __init__(self):
        super().__init__('cmd_mux')
        teams = list(self.declare_parameter('teams', ['blue', 'magenta']).value)
        n = int(self.declare_parameter('robots_per_team', 5).value)
        rate = float(self.declare_parameter('rate_hz', 60.0).value)
        self.timeout_s = float(self.declare_parameter('timeout_s', 0.5).value)
        self.cmd = [[0.0, 0.0, 0.0] for _ in range(len(teams) * n)]
        self.stamp = [None] * len(self.cmd)
        for ti, team in enumerate(teams):
            for rid in range(1, n + 1):
                k = ti * n + rid - 1
                self.create_subscription(
                    Twist, f'/{team}/robot{rid}/cmd_vel', lambda m, k=k: self.on_cmd(k, m), 10)
        self.pub = self.create_publisher(Float32MultiArray, '/sim/cmd_all', 10)
        self.create_timer(1.0 / rate, self.on_timer)

    def on_cmd(self, k, m):
        self.cmd[k] = [m.linear.x, m.linear.y, m.angular.z]
        self.stamp[k] = self.get_clock().now()

    def on_timer(self):
        now = self.get_clock().now()
        out = []
        for c, t in zip(self.cmd, self.stamp):
            fresh = t is not None and (now - t).nanoseconds * 1e-9 <= self.timeout_s
            out += c if fresh else [0.0, 0.0, 0.0]
        self.pub.publish(Float32MultiArray(data=[float(v) for v in out]))


def main():
    rclpy.init()
    node = CmdMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
