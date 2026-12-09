// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// ROS-free inputs and outputs of one behavior cycle. behavior_node fills
// RobotInputs from its topics; the headless arena (musashi_arena) fills it from
// its own 2D world. Both then run the same fill_world() and Behavior::main(),
// so the strategy sees exactly the same world model in both.
// All positions here are in the shared map frame (the arena is the map).
#pragma once

#include <vector>

#include "musashi_behavior/world_model.hpp"

namespace musashi_behavior
{

// What a teammate broadcast on team/state (musashi_msgs/PlayerState).
struct MateState
{
  int id{0};
  int action{0};
  int state{0};
  int role{0};
  int haveball{0};
  int orders[MAX_ROBOT_NUM]{};
  double x{0.0}, y{0.0}, yaw{0.0};     // map frame
  double ball_distance{-1.0};          // relative to the mate, -1 = not seen
  double ball_angle{0.0};
};

struct RobotInputs
{
  bool have_pose{false};
  double x{0.0}, y{0.0}, yaw{0.0};     // localization/pose, map frame
  bool have_odom{false};
  double vx{0.0}, vy{0.0}, wz{0.0};    // odom twist, base_link frame
  bool ball_fresh{false};
  double bx{0.0}, by{0.0}, bvx{0.0}, bvy{0.0};   // vision/ball, map frame
  bool have_ball_sensor{false};
  double ball_sensor_range{0.0};       // m; > ball_sensor_max = nothing in the mouth
  double ball_sensor_max{0.3};
  bool mates_fresh{false};
  std::vector<MateState> mates;        // may include our own id (ignored)
  std::vector<std::pair<double, double>> obstacles;  // other robots in view, map frame
};

struct RobotOutputs
{
  double vx{0.0}, vy{0.0}, vr{0.0};    // cmd_vel, base_link frame
  int kick_power{0};                   // > 0 = kick request (before the recharge gate)
  int kick_height{0};
  int finger{0};
};

// RobotInputs -> WorldModel in the team frame (+x = opponent goal).
void fill_world(WorldModel & d, const RobotInputs & in, int robot_id, int attack_direction,
  double now_ms);

// The PlayerState fields this robot broadcasts, as a MateState in the map frame.
MateState make_mate_state(const WorldModel & d, int attack_direction);

RobotOutputs make_outputs(const WorldModel & d);

}  // namespace musashi_behavior
