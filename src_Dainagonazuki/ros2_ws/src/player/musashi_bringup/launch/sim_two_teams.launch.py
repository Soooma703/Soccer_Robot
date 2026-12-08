# Copyright 2026 Hibikino-Musashi
# SPDX-License-Identifier: MIT
"""Start two full teams (default 5 v 5) for Isaac Sim, truth-perception mode.

Per robot, under /<team>/robot<N>:  behavior_node + truth_perception
Per team, under /<team>:            team_relay (team/mates)
All nodes use the simulator /clock.

  ros2 launch musashi_bringup sim_two_teams.launch.py
  ros2 launch musashi_bringup sim_two_teams.launch.py robots_per_team:=1 teams:=blue

Isaac Sim provides, per robot: odom, imu/data, ball_sensor (and raw_image for
image-mode robots) and consumes cmd_vel, kick, finger/command; plus one global
/ground_truth and /clock.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# blue attacks +x of the map, magenta attacks -x (swap at half time).
TEAM_SETTINGS = {
    'blue': {'color': 0, 'attack_direction': 1},     # legacy CYAN
    'magenta': {'color': 1, 'attack_direction': -1},
}


def make_nodes(context):
    teams = [t for t in LaunchConfiguration('teams').perform(context).split(',') if t]
    n = int(LaunchConfiguration('robots_per_team').perform(context))
    field = LaunchConfiguration('field').perform(context)
    fixed_role = int(LaunchConfiguration('fixed_role').perform(context))
    debug = LaunchConfiguration('debug_print').perform(context).lower() == 'true'
    field_yaml = os.path.join(
        get_package_share_directory('musashi_geometry'), 'config', f'field_{field}.yaml')

    common = {'use_sim_time': True}
    nodes = []
    if LaunchConfiguration('mock_sim').perform(context).lower() == 'true':
        # Kinematic stand-in for Isaac Sim (tests only); it owns /clock.
        nodes.append(Node(
            package='musashi_sim_support', executable='mock_sim', name='mock_sim',
            parameters=[{'teams': teams, 'robots_per_team': n,
                         'field_length': 22.0 if field == 'msl' else 8.0,
                         'field_width': 14.0 if field == 'msl' else 6.2}]))
    for team in teams:
        s = TEAM_SETTINGS[team]
        nodes.append(Node(
            package='musashi_sim_support', executable='team_relay', name='team_relay',
            namespace=team, parameters=[common, {'robots_per_team': n}]))
        for rid in range(1, n + 1):
            ns = f'{team}/robot{rid}'
            nodes.append(Node(
                package='musashi_behavior', executable='behavior_node', name='behavior_node',
                namespace=ns, output='screen',
                parameters=[field_yaml, common, {
                    'robot_id': rid,
                    'goalie_id': 1,
                    'team': team,
                    'team_color': s['color'],
                    'attack_direction': s['attack_direction'],
                    'fixed_role': fixed_role,
                    'debug_print': debug,
                }],
                remappings=[('team/mates', f'/{team}/team/mates')]))
            nodes.append(Node(
                package='musashi_sim_support', executable='truth_perception',
                name='truth_perception', namespace=ns,
                parameters=[common, {
                    'team': team,
                    'robot_id': rid,
                    'robots_per_team': n,
                    'team_order': ['blue', 'magenta'],
                }]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('teams', default_value='blue,magenta'),
        DeclareLaunchArgument('robots_per_team', default_value='5'),
        DeclareLaunchArgument('field', default_value='msl',
                              description='lab | japan2024 | msl'),
        DeclareLaunchArgument('fixed_role', default_value='0',
                              description='0 = dynamic roles; 1 = legacy (all Alpha)'),
        DeclareLaunchArgument('debug_print', default_value='false'),
        DeclareLaunchArgument('mock_sim', default_value='false',
                              description='true = run the kinematic stand-in instead of Isaac Sim'),
        OpaqueFunction(function=make_nodes),
    ])
