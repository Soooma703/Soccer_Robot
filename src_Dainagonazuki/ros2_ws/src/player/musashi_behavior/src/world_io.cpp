// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// fill_world(): the conversion behavior_node did inline before (unchanged
// logic), shared with the headless arena.
#include "musashi_behavior/world_io.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

#include "musashi_geometry/field.hpp"

namespace musashi_behavior
{

namespace mg = musashi_geometry;

namespace
{
void set_relative(Object & o, const Position & me)
{
  o.distance = muDistance(me, o.position);
  o.angle = muAngle(me, o.position, me.angle);
}
}  // namespace

void fill_world(WorldModel & d, const RobotInputs & in, int robot_id, int dir, double now_ms)
{
  // --- self ---
  if (in.have_pose) {
    const mg::Pose2D t = mg::map_to_team(mg::Pose2D{in.x, in.y, in.yaw}, dir);
    d.position.x = t.x;
    d.position.y = t.y;
    d.position.angle = t.angle;
    d.position.confidence = 1.0;
  }
  if (in.have_odom) {
    d.hardware.motors.real.vx = in.vx;
    d.hardware.motors.real.vy = in.vy;
    d.hardware.motors.real.vr = in.wz;
    const mg::Vec2 v = mg::rotate({in.vx, in.vy}, d.position.angle);
    d.speed = Vector(v.x, v.y);
    d.odometry.velocity = d.speed.norm;
    d.odometry.omega = in.wz;
  }

  // --- fixed points ---
  set_relative(d.goal, d.position);
  set_relative(d.myGoal, d.position);
  set_relative(d.center, d.position);

  // --- ball ---
  if (in.ball_fresh) {
    const mg::Vec2 bp = mg::map_to_team(mg::Vec2{in.bx, in.by}, dir);
    const mg::Vec2 bv = mg::map_to_team(mg::Vec2{in.bvx, in.bvy}, dir);
    d.ball.position.x = bp.x;
    d.ball.position.y = bp.y;
    d.ball.speed = Vector(bv.x, bv.y);
    set_relative(d.ball, d.position);
    d.ball.raw = Polar(d.ball.distance, d.ball.angle);
    d.ball.time = now_ms;
  } else {
    d.ball.distance = -1.0;
    d.ball.raw = Polar();
    d.ball.speed = Vector();
  }

  // --- ball sensor (legacy unit: raw distance, < 150 = ball in the mouth) ---
  if (in.have_ball_sensor) {
    const double r = in.ball_sensor_range;
    d.hardware.sensored_ball_distance =
      (std::isfinite(r) && r <= in.ball_sensor_max) ? static_cast<int>(r * 1000.0) : 1000;
  } else {
    d.hardware.sensored_ball_distance = 0;  // no sensor: vision alone decides
  }

  // --- teammates (others only, indexed by id - 1) ---
  for (auto & t : d.teammates) {t = Teammate();}
  if (in.mates_fresh) {
    for (const auto & s : in.mates) {
      if (s.id < 1 || s.id > MAX_ROBOT_NUM || s.id == robot_id) {continue;}
      Teammate & t = d.teammates[s.id - 1];
      t.available = 1;
      t.id = s.id;
      t.action = s.action;
      t.state = s.state;
      t.role = s.role;
      t.haveBall = s.haveball;
      for (int k = 0; k < MAX_ROBOT_NUM; ++k) {t.orders[k] = s.orders[k];}
      const mg::Pose2D tp = mg::map_to_team(mg::Pose2D{s.x, s.y, s.yaw}, dir);
      t.position = Position(tp.x, tp.y, tp.angle);
      set_relative(t, d.position);
      t.ball.distance = s.ball_distance;
      t.ball.angle = s.ball_angle;
      t.ball.raw = Polar(s.ball_distance, s.ball_angle);
      if (s.ball_distance >= 0.0) {
        const mg::Vec2 bw = mg::from_relative_polar(tp, mg::Polar{s.ball_distance, s.ball_angle});
        t.ball.position = Position(bw.x, bw.y);
      }
      t.time = now_ms;
    }
  }

  // --- obstacles: nearest first, flag the ones that are teammates ---
  for (auto & o : d.obstacles) {o = Obstacle();}
  std::vector<Obstacle> list;
  for (const auto & p : in.obstacles) {
    const mg::Vec2 op = mg::map_to_team(mg::Vec2{p.first, p.second}, dir);
    Obstacle o;
    o.position = Position(op.x, op.y);
    set_relative(o, d.position);
    o.raw = Polar(o.distance, o.angle);
    o.time = now_ms;
    for (const auto & t : d.teammates) {
      if (t.available && muDistance(t.position, o.position) < 0.5) {o.teammate = 1;}
    }
    list.push_back(o);
  }
  std::sort(list.begin(), list.end(),
    [](const Obstacle & a, const Obstacle & b) {return a.distance < b.distance;});
  for (size_t i = 0; i < list.size() && i < static_cast<size_t>(MAX_WHOLE_OBSTACLE_NUM); ++i) {
    d.obstacles[i] = list[i];
  }
}

MateState make_mate_state(const WorldModel & d, int dir)
{
  MateState s;
  s.id = d.id;
  s.action = d.action;
  s.state = d.state;
  s.role = d.role;
  s.haveball = d.haveBall;
  std::copy(std::begin(d.orders), std::end(d.orders), std::begin(s.orders));
  const mg::Pose2D me = mg::team_to_map(
    mg::Pose2D{d.position.x, d.position.y, d.position.angle}, dir);
  s.x = me.x;
  s.y = me.y;
  s.yaw = me.angle;
  s.ball_distance = d.ball.distance;
  s.ball_angle = d.ball.angle;
  return s;
}

RobotOutputs make_outputs(const WorldModel & d)
{
  RobotOutputs o;
  o.vx = d.hardware.com.motor.vx;
  o.vy = d.hardware.com.motor.vy;
  o.vr = d.hardware.com.motor.vr;
  o.kick_power = d.hardware.kicker.power;
  o.kick_height = d.hardware.variablekicker.height;
  o.finger = d.hardware.finger;
  return o;
}

}  // namespace musashi_behavior
