# Copyright 2026 Hibikino-Musashi
# SPDX-License-Identifier: MIT
from geometry_msgs.msg import Pose
from musashi_msgs.msg import PlayerState

from musashi_sim_support.team_relay import build_mates
from musashi_sim_support.truth_perception import in_view, robot_index, split_ground_truth

ORDER = ['blue', 'magenta']


def pose(x, y, on=True):
    p = Pose()
    p.position.x, p.position.y = float(x), float(y)
    p.orientation.w = 1.0 if on else 0.0
    return p


def test_robot_index():
    assert robot_index(ORDER, 5, 'blue', 1) == 1
    assert robot_index(ORDER, 5, 'blue', 5) == 5
    assert robot_index(ORDER, 5, 'magenta', 1) == 6
    assert robot_index(ORDER, 5, 'magenta', 5) == 10


def test_split_excludes_self_and_absent():
    poses = [pose(0, 0)] + [pose(i, 0) for i in range(1, 11)]
    poses[7] = pose(0, 0, on=False)  # magenta robot 2 not on the field
    ball, me, others = split_ground_truth(poses, ORDER, 5, 'blue', 3)
    assert ball.position.x == 0.0
    assert me.position.x == 3.0
    assert len(others) == 8
    assert all(o.position.x != 3.0 for o in others)


def test_in_view():
    assert in_view(pose(0, 0), pose(3, 4), 5.0)
    assert not in_view(pose(0, 0), pose(3, 4.1), 5.0)


def test_build_mates_drops_stale():
    s1, s3 = PlayerState(), PlayerState()
    s1.id, s3.id = 1, 3
    out = build_mates({1: (10.0, s1), 3: (8.0, s3)}, now_s=10.5, timeout_s=1.0)
    assert len(out) == 5
    assert out[0].id == 1
    assert out[2].id == 0
