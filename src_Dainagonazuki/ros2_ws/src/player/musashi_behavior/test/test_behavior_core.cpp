// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// Smoke tests of the ported strategy without ROS: build a WorldModel by hand,
// run Behavior::main() and check the commanded motion makes sense.
#include <gtest/gtest.h>

#include <cmath>

#include "core/behavior.h"
#include "musashi_behavior/referee.hpp"

using namespace musashi_behavior;  // NOLINT

namespace
{
double g_now_ms = 0.0;

struct Fixture : public ::testing::Test
{
  void SetUp() override
  {
    g_now_ms = 1000.0;
    tick_source() = [] {return g_now_ms;};
    set_field(musashi_geometry::field_preset("msl"));
    fixed_role() = 1;
    data = WorldModel();
    data.reset_field_points();
    data.id = 2;
    data.loopTime = 33.3;
    data.SRloopTime = 33.3;
    behavior.initialize(data);
  }

  void see_ball(double x, double y)
  {
    data.ball.position = Position(x, y);
    data.ball.distance = muDistance(data.position, data.ball.position);
    data.ball.angle = muAngle(data.position, data.ball.position, data.position.angle);
    data.ball.raw = Polar(data.ball.distance, data.ball.angle);
  }

  // Run n cycles, feeding the commanded velocity back as the measured one.
  void run(int n)
  {
    for (int i = 0; i < n; ++i) {
      behavior.main(data);
      data.hardware.motors.real.vx = data.hardware.com.motor.vx;
      data.hardware.motors.real.vy = data.hardware.com.motor.vy;
      data.hardware.motors.real.vr = data.hardware.com.motor.vr;
      g_now_ms += data.loopTime;
    }
  }

  Behavior behavior;
  WorldModel data;
};
}  // namespace

TEST_F(Fixture, StopActionKeepsRobotStill)
{
  data.action = Action::Stop;
  see_ball(2.0, 0.0);
  run(5);
  EXPECT_NEAR(data.hardware.com.motor.vx, 0.0, 1e-9);
  EXPECT_NEAR(data.hardware.com.motor.vy, 0.0, 1e-9);
}

TEST_F(Fixture, StartGoesToInPlayAndApproachesBall)
{
  data.position = Position(-2.0, 0.0, 0.0);
  see_ball(1.0, 0.0);
  data.action = Action::Start;
  run(30);
  EXPECT_EQ(data.action, Action::InPlay);
  EXPECT_EQ(data.role, Role::Alpha);
  // Ball straight ahead: the robot should drive forward, not backward.
  EXPECT_GT(data.hardware.com.motor.vx, 0.1);
  // Acceleration limit of the legacy main(): |dv| <= 3 m/s^2 * dt per cycle.
  EXPECT_LE(std::hypot(data.hardware.com.motor.vx, data.hardware.com.motor.vy), 2.0 + 1e-6);
}

TEST_F(Fixture, GoalieRoleRunsGoalie)
{
  data.role = Role::Goalie;
  data.id = 1;
  data.position = Position(-10.5, 0.0, 0.0);
  see_ball(0.0, 0.0);
  data.action = Action::Start;
  run(10);
  EXPECT_EQ(data.role, Role::Goalie);
}

TEST_F(Fixture, PositionThenStartRunsSetPlay)
{
  data.position = Position(-3.0, 1.0, 0.0);
  see_ball(0.0, 0.0);
  data.action = Action::Position::MyKickOff;
  run(5);
  EXPECT_EQ(data.lastAction, Action::Position::MyKickOff);
  data.action = Action::Start;
  run(1);
  EXPECT_EQ(data.action, Action::Run::MyKickOff);
}

TEST(Referee, Mapping)
{
  EXPECT_EQ(*referee_to_action("KICKOFF", true), Action::Position::MyKickOff);
  EXPECT_EQ(*referee_to_action("kickoff", false), Action::Position::OppKickOff);
  EXPECT_EQ(*referee_to_action("START", false), Action::Start);
  EXPECT_EQ(*referee_to_action("GOAL", true), Action::MyGoal);
  EXPECT_FALSE(referee_to_action("WELCOME", true).has_value());
}
