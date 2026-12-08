// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// Field dimensions (legacy parameter.h) and the map <-> team frame transform.
//
// Naming: legacy FIELD_HEIGHT is the long side (along x, goal to goal) and
// FIELD_WIDTH the short side (along y). Here they are `length` and `width`;
// the *_depth members are the legacy *_HEIGHT values of the areas.
//
// Team frame: the legacy behaviour code assumes +x points at the opponent goal.
// In ROS the map frame is shared by both teams, so each robot converts with
// its `attack_direction` (+1: attacks +x of the map, -1: attacks -x).
#pragma once

#include <string>
#include <stdexcept>

#include "musashi_geometry/geometry.hpp"

namespace musashi_geometry
{

struct FieldDims
{
  double line_width{0.130};
  double length{8.0};               // FIELD_HEIGHT
  double width{6.2};                // FIELD_WIDTH
  double goal_width{2.0};           // GOAL_WIDTH
  double goal_depth{1.0};           // GOAL_HEIGHT
  double goal_area_width{3.0};      // GOAL_AREA_WIDTH
  double goal_area_depth{0.5};      // GOAL_AREA_HEIGHT
  double penalty_area_width{4.3};   // PENALTY_AREA_WIDTH
  double penalty_area_depth{1.5};   // PENALTY_AREA_HEIGHT
  double center_radius{1.0};        // CENTER_RADIUS
  double corner_radius{0.5};        // CORNER_RADIUS

  // Points in the team frame (data.cpp: goal, myGoal, center).
  Vec2 opponent_goal() const {return {length / 2.0, 0.0};}
  Vec2 own_goal() const {return {-length / 2.0, 0.0};}
  static constexpr Vec2 center() {return {0.0, 0.0};}

  bool in_field(const Vec2 & p, double margin = 0.0) const
  {
    return std::fabs(p.x) <= length / 2.0 + margin && std::fabs(p.y) <= width / 2.0 + margin;
  }
  // Own penalty area in the team frame.
  bool in_own_penalty_area(const Vec2 & p, double margin = 0.0) const
  {
    return p.x <= -length / 2.0 + penalty_area_depth + margin &&
           std::fabs(p.y) <= penalty_area_width / 2.0 + margin;
  }
  bool in_own_goal_area(const Vec2 & p, double margin = 0.0) const
  {
    return p.x <= -length / 2.0 + goal_area_depth + margin &&
           std::fabs(p.y) <= goal_area_width / 2.0 + margin;
  }
  bool in_opponent_penalty_area(const Vec2 & p, double margin = 0.0) const
  {
    return p.x >= length / 2.0 - penalty_area_depth - margin &&
           std::fabs(p.y) <= penalty_area_width / 2.0 + margin;
  }
};

// Presets copied from parameter.h. "lab" is the one active in the legacy code
// (Field KoGeiDai); "msl" is the RoboCup MSL field used for the 5v5 simulation.
inline FieldDims field_preset(const std::string & name)
{
  FieldDims f;
  if (name == "lab" || name == "kogeidai") {
    return f;
  }
  if (name == "japan2024") {
    f.line_width = 0.125; f.length = 8.0; f.width = 6.0;
    f.goal_width = 2.0; f.goal_depth = 0.5;
    f.goal_area_width = 3.0; f.goal_area_depth = 0.5;
    f.penalty_area_width = 4.0; f.penalty_area_depth = 1.5;
    f.center_radius = 1.0; f.corner_radius = 0.5;
    return f;
  }
  if (name == "msl") {  // "World Cup Sydney2019" block
    f.line_width = 0.125; f.length = 22.0; f.width = 14.0;
    f.goal_width = 2.4; f.goal_depth = 1.0;
    f.goal_area_width = 3.9; f.goal_area_depth = 0.75;
    f.penalty_area_width = 6.9; f.penalty_area_depth = 2.25;
    f.center_radius = 2.0; f.corner_radius = 0.75;
    return f;
  }
  throw std::invalid_argument("unknown field preset: " + name);
}

// map frame <-> team frame. attack_direction is +1 or -1.
inline Vec2 map_to_team(const Vec2 & p, int attack_direction)
{
  return (attack_direction >= 0) ? p : -p;
}
inline Vec2 team_to_map(const Vec2 & p, int attack_direction)
{
  return map_to_team(p, attack_direction);  // the transform is its own inverse
}
inline double map_to_team_angle(double a, int attack_direction)
{
  return (attack_direction >= 0) ? limit_pi(a) : limit_pi(a + kPi);
}
inline double team_to_map_angle(double a, int attack_direction)
{
  return map_to_team_angle(a, attack_direction);
}
inline Pose2D map_to_team(const Pose2D & p, int attack_direction)
{
  const Vec2 v = map_to_team(p.xy(), attack_direction);
  return {v.x, v.y, map_to_team_angle(p.angle, attack_direction)};
}
inline Pose2D team_to_map(const Pose2D & p, int attack_direction)
{
  return map_to_team(p, attack_direction);
}

}  // namespace musashi_geometry
