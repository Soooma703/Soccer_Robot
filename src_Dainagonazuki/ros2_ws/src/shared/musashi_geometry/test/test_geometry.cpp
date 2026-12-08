// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include "musashi_geometry/geometry.hpp"
#include "musashi_geometry/field.hpp"

namespace mg = musashi_geometry;
constexpr double kEps = 1e-9;

TEST(Angles, LimitPi)
{
  EXPECT_NEAR(mg::limit_pi(0.0), 0.0, kEps);
  EXPECT_NEAR(mg::limit_pi(3.0 * M_PI / 2.0), -M_PI / 2.0, kEps);
  EXPECT_NEAR(mg::limit_pi(-3.0 * M_PI / 2.0), M_PI / 2.0, kEps);
  EXPECT_NEAR(mg::limit_pi(M_PI), M_PI, kEps);
  EXPECT_NEAR(mg::limit_pi(-M_PI), M_PI, kEps);
  EXPECT_NEAR(mg::limit_pi(7.0 * M_PI), M_PI, 1e-9);
}

TEST(Angles, LimitPositive)
{
  EXPECT_NEAR(mg::limit_positive(-M_PI / 2.0), 3.0 * M_PI / 2.0, kEps);
  EXPECT_NEAR(mg::limit_positive(5.0 * M_PI), M_PI, 1e-9);
}

TEST(Angles, DifferenceIsShortestAndNonNegative)
{
  EXPECT_NEAR(mg::angle_difference(0.1, -0.1), 0.2, kEps);
  EXPECT_NEAR(mg::angle_difference(-0.1, 0.1), 0.2, kEps);
  EXPECT_NEAR(mg::angle_difference(M_PI - 0.1, -M_PI + 0.1), 0.2, kEps);
}

TEST(Angles, BetweenAcrossWrap)
{
  EXPECT_NEAR(mg::angle_between(0.2, 0.4), 0.3, kEps);
  // Half-way across the wrap is the direction pi (+pi and -pi are the same).
  EXPECT_NEAR(mg::angle_difference(mg::angle_between(M_PI - 0.1, -M_PI + 0.1), M_PI), 0.0, kEps);
}

TEST(Points, AngleToWithOffset)
{
  const mg::Pose2D robot{1.0, 1.0, M_PI / 2.0};
  const mg::Pose2D ball{2.0, 1.0};
  EXPECT_NEAR(mg::angle_to(robot, ball), 0.0, kEps);
  // Ball straight ahead in world x, robot facing +y: ball is to the right.
  EXPECT_NEAR(mg::angle_to(robot, ball, robot.angle), -M_PI / 2.0, kEps);
}

TEST(Points, RelativePolarRoundTrip)
{
  const mg::Pose2D robot{-2.0, 0.5, 0.7};
  const mg::Vec2 p{1.5, -3.0};
  const mg::Polar rel = mg::to_relative_polar(robot, p);
  const mg::Vec2 back = mg::from_relative_polar(robot, rel);
  EXPECT_NEAR(back.x, p.x, 1e-9);
  EXPECT_NEAR(back.y, p.y, 1e-9);
}

TEST(Vectors, Theta2Signed)
{
  EXPECT_NEAR(mg::theta2({1, 0}, {0, 1}), M_PI / 2.0, kEps);
  EXPECT_NEAR(mg::theta2({0, 1}, {1, 0}), -M_PI / 2.0, kEps);
  EXPECT_NEAR(mg::cross({1, 0}, {0, 1}), 1.0, kEps);
}

TEST(Field, Presets)
{
  const auto msl = mg::field_preset("msl");
  EXPECT_DOUBLE_EQ(msl.length, 22.0);
  EXPECT_DOUBLE_EQ(msl.width, 14.0);
  EXPECT_DOUBLE_EQ(msl.opponent_goal().x, 11.0);
  EXPECT_DOUBLE_EQ(mg::field_preset("lab").length, 8.0);
  EXPECT_THROW(mg::field_preset("nope"), std::invalid_argument);
}

TEST(Field, Areas)
{
  const auto f = mg::field_preset("msl");
  EXPECT_TRUE(f.in_own_penalty_area({-10.0, 0.0}));
  EXPECT_FALSE(f.in_own_penalty_area({-8.0, 0.0}));
  EXPECT_TRUE(f.in_own_goal_area({-10.5, 1.0}));
  EXPECT_TRUE(f.in_opponent_penalty_area({10.0, 3.0}));
  EXPECT_FALSE(f.in_field({12.0, 0.0}));
}

TEST(Field, TeamFrame)
{
  const mg::Pose2D p{3.0, -1.0, 0.25};
  const auto t = mg::map_to_team(p, -1);
  EXPECT_NEAR(t.x, -3.0, kEps);
  EXPECT_NEAR(t.y, 1.0, kEps);
  EXPECT_NEAR(t.angle, mg::limit_pi(0.25 + M_PI), kEps);
  const auto back = mg::team_to_map(t, -1);
  EXPECT_NEAR(back.x, p.x, kEps);
  EXPECT_NEAR(back.angle, p.angle, kEps);
  EXPECT_NEAR(mg::map_to_team(p, 1).x, 3.0, kEps);
}
