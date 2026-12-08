# Copyright 2026 Hibikino-Musashi
# SPDX-License-Identifier: MIT
"""team_relay: team communication for one team in the simulator.

Run in the team namespace (e.g. /blue). Collects robot<N>/team/state from
every robot and republishes them together as team/mates at `rate_hz`, which
each behavior_node subscribes to. This replaces the legacy Wi-Fi multicast
(COMMDATA over UDP) for simulation; on the real robots the same topics go
over the network through DDS.

States older than `timeout_s` are dropped (id = 0), which the behavior reads
as "teammate not available", like a robot that stopped sending.
"""
import rclpy
from rclpy.node import Node

from musashi_msgs.msg import PlayerState, PlayerStates

NUM_SLOTS = 5  # PlayerStates.players is a fixed array of 5


def build_mates(latest, now_s, timeout_s):
    """latest: {id: (stamp_s, PlayerState)} -> list of NUM_SLOTS PlayerState."""
    out = [PlayerState() for _ in range(NUM_SLOTS)]
    for rid, (t, state) in latest.items():
        if 1 <= rid <= NUM_SLOTS and now_s - t <= timeout_s:
            out[rid - 1] = state
    return out


class TeamRelay(Node):

    def __init__(self):
        super().__init__('team_relay')
        n = int(self.declare_parameter('robots_per_team', 5).value)
        rate = float(self.declare_parameter('rate_hz', 10.0).value)
        self.timeout_s = float(self.declare_parameter('timeout_s', 1.0).value)
        self.latest = {}
        for rid in range(1, n + 1):
            self.create_subscription(
                PlayerState, f'robot{rid}/team/state',
                lambda msg, rid=rid: self.on_state(rid, msg), 10)
        self.pub = self.create_publisher(PlayerStates, 'team/mates', 10)
        self.create_timer(1.0 / rate, self.on_timer)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, rid, msg):
        self.latest[rid] = (self.now_s(), msg)

    def on_timer(self):
        msg = PlayerStates()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.players = build_mates(self.latest, self.now_s(), self.timeout_s)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TeamRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
