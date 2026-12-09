// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// Linux / ROS 2 replacements for what the legacy strategy code took from the
// binary-only musashi.lib, parameter.h and hardware.h. Geometry is delegated
// to musashi_geometry; time comes from the node's ROS clock (sim time aware).
#pragma once

#include <cmath>
#include <cstdlib>
#include <functional>
#include <random>
#include <utility>
#include <vector>

#include "musashi_geometry/geometry.hpp"
#include "musashi_geometry/field.hpp"

namespace musashi_behavior
{

using std::abs;  // legacy MSVC code calls abs() on doubles
using std::swap;
using std::vector;

template<class T>
inline T pow2(T v) {return v * v;}

#ifndef DEG_TO_RAD
#define DEG_TO_RAD (M_PI / 180.0)
#endif
#ifndef RAD_TO_DEG
#define RAD_TO_DEG (180.0 / M_PI)
#endif

// --- musashi.lib value types ----------------------------------------------
class MuPoint
{
public:
  MuPoint() = default;
  MuPoint(double x_, double y_) : x(x_), y(y_) {}
  virtual ~MuPoint() = default;
  double x{0.0};
  double y{0.0};
  MuPoint operator+(const MuPoint & o) const {return {x + o.x, y + o.y};}
  MuPoint operator-(const MuPoint & o) const {return {x - o.x, y - o.y};}
  MuPoint operator*(double v) const {return {x * v, y * v};}
  MuPoint operator/(double v) const {return {x / v, y / v};}
  MuPoint & operator+=(const MuPoint & o) {x += o.x; y += o.y; return *this;}
  MuPoint & operator-=(const MuPoint & o) {x -= o.x; y -= o.y; return *this;}
  MuPoint & operator*=(double v) {x *= v; y *= v; return *this;}
  MuPoint & operator/=(double v) {x /= v; y /= v; return *this;}
};

class MuVector
{
public:
  MuVector() = default;
  MuVector(double x_, double y_) : x(x_), y(y_) {}
  virtual ~MuVector() = default;
  double x{0.0};
  double y{0.0};
  MuVector operator+(const MuVector & o) const {return {x + o.x, y + o.y};}
  MuVector operator-(const MuVector & o) const {return {x - o.x, y - o.y};}
  MuVector operator*(double v) const {return {x * v, y * v};}
  MuVector operator/(double v) const {return {x / v, y / v};}
  MuVector & operator+=(const MuVector & o) {x += o.x; y += o.y; return *this;}
  MuVector & operator-=(const MuVector & o) {x -= o.x; y -= o.y; return *this;}
  MuVector & operator*=(double v) {x *= v; y *= v; return *this;}
  MuVector & operator/=(double v) {x /= v; y /= v; return *this;}
  MuVector operator+(double v) const {return {x + v, y + v};}
  MuVector operator-(double v) const {return {x - v, y - v};}
};

class MuPolar
{
public:
  MuPolar() = default;
  MuPolar(double d, double a) : distance(d), angle(a) {}
  virtual ~MuPolar() = default;
  double distance{0.0};
  double angle{0.0};
  MuPolar operator+(const MuPolar & o) const {return {distance + o.distance, angle + o.angle};}
  MuPolar operator-(const MuPolar & o) const {return {distance - o.distance, angle - o.angle};}
  MuPolar operator*(double v) const {return {distance * v, angle * v};}
  MuPolar operator/(double v) const {return {distance / v, angle / v};}
};

inline musashi_geometry::Vec2 to_vec2(const MuVector & v) {return {v.x, v.y};}

// --- musashi.lib functions ------------------------------------------------
inline MuPoint muPoint(double x, double y) {return {x, y};}
inline MuVector muVector(double x, double y) {return {x, y};}
inline MuPolar muPolar(double d, double a) {return {d, a};}
inline double muLimit2PI(double a) {return musashi_geometry::limit_pi(a);}
inline double muLimit2Positive(double a) {return musashi_geometry::limit_positive(a);}
inline double muAngleDifference(double a1, double a2)
{
  return musashi_geometry::angle_difference(a1, a2);
}
inline double muAngleBetween(double a1, double a2) {return musashi_geometry::angle_between(a1, a2);}
inline double muNorm(const MuVector & v) {return musashi_geometry::norm(to_vec2(v));}
inline double muTheta(const MuVector & v) {return musashi_geometry::theta(to_vec2(v));}
inline double muNorm2(const MuVector & a, const MuVector & b)
{
  return musashi_geometry::norm2(to_vec2(a), to_vec2(b));
}
inline double muTheta2(const MuVector & a, const MuVector & b)
{
  return musashi_geometry::theta2(to_vec2(a), to_vec2(b));
}
inline double muDot(const MuVector & a, const MuVector & b)
{
  return musashi_geometry::dot(to_vec2(a), to_vec2(b));
}
inline double muCross(const MuVector & a, const MuVector & b)
{
  return musashi_geometry::cross(to_vec2(a), to_vec2(b));
}
inline MuVector muNormalize(const MuVector & v)
{
  const auto n = musashi_geometry::normalize(to_vec2(v));
  return {n.x, n.y};
}
inline double muDistance(double x1, double y1, double x2, double y2)
{
  return musashi_geometry::distance(x1, y1, x2, y2);
}
inline double muDistance(const MuPoint & a, const MuPoint & b)
{
  return musashi_geometry::distance(a.x, a.y, b.x, b.y);
}
inline double muAngle(double x1, double y1, double x2, double y2, double offset = 0.0)
{
  return musashi_geometry::angle_to(x1, y1, x2, y2, offset);
}
inline double muAngle(const MuPoint & a, const MuPoint & b, double offset = 0.0)
{
  return musashi_geometry::angle_to(a.x, a.y, b.x, b.y, offset);
}
// Hyperbolic tangent sigmoid (MATLAB tansig).
inline double muTansig(double x) {return 2.0 / (1.0 + std::exp(-2.0 * x)) - 1.0;}
inline double muRandRange(double lo, double hi)
{
  static std::mt19937 gen{12345u};
  return std::uniform_real_distribution<double>(lo, hi)(gen);
}
// Keyboard input does not exist on the robot side any more.
inline int muKeyPush(int) {return 0;}
inline int muKeyDown(int) {return 0;}
// Wii remote rumble (operator feedback) has no counterpart.
inline void WiiRumble(int) {}

// --- time -------------------------------------------------------------------
// muGetTickCount() returned milliseconds. behavior_node installs a clock that
// reads the ROS clock, so timers follow /clock when use_sim_time is true.
inline std::function<double()> & tick_source()
{
  static std::function<double()> src = [] {return 0.0;};
  return src;
}
inline double muGetTickCount() {return tick_source()();}

// --- field (parameter.h) ----------------------------------------------------
// Runtime values so one binary serves the lab field and the MSL field.
inline double LINE_WIDTH = 0.130;
inline double FIELD_WIDTH = 6.2;
inline double FIELD_HEIGHT = 8.0;
inline double GOAL_WIDTH = 2.0;
inline double GOAL_HEIGHT = 1.0;
inline double GOAL_AREA_WIDTH = 3.0;
inline double GOAL_AREA_HEIGHT = 0.5;
inline double PENALTY_AREA_WIDTH = 4.3;
inline double PENALTY_AREA_HEIGHT = 1.5;
inline double CENTER_RADIUS = 1.0;
inline double CORNER_RADIUS = 0.5;

inline void set_field(const musashi_geometry::FieldDims & f)
{
  LINE_WIDTH = f.line_width;
  FIELD_WIDTH = f.width;
  FIELD_HEIGHT = f.length;
  GOAL_WIDTH = f.goal_width;
  GOAL_HEIGHT = f.goal_depth;
  GOAL_AREA_WIDTH = f.goal_area_width;
  GOAL_AREA_HEIGHT = f.goal_area_depth;
  PENALTY_AREA_WIDTH = f.penalty_area_width;
  PENALTY_AREA_HEIGHT = f.penalty_area_depth;
  CENTER_RADIUS = f.center_radius;
  CORNER_RADIUS = f.corner_radius;
}

#define DEFENSE_BEHAVIOR 4

// role.cpp ROLE / ROLE_TEST: 0 = dynamic roles, 1..4 = every field player
// gets that role (legacy default 1 = Alpha). Set from the fixed_role parameter.
inline int & fixed_role()
{
  static int value = 1;
  return value;
}

// Strategy used in play: 1 = the legacy behaviour (Ver1), 2 = Ver2 tactics
// (src/core/v2). Set-plays always run the legacy code. Set from the strategy parameter.
inline int & strategy_version()
{
  static int value = 1;
  return value;
}

// --- hardware.h -------------------------------------------------------------
#define USE_BALLSENSOR 1
#define KICKER_MIN_POWER (1)
#define KICKER_LOW_POWER (2)
#define KICKER_MID_POWER (3)
#define KICKER_HIGH_POWER (4)
#define KICKER_MAX_POWER (5)
#define KICKER_VERY_LOW (0x0001)
#define KICKER_LOW (0x0002)
#define KICKER_MID (0x0003)
#define KICKER_HIGH (0x0004)
#define KICKER_VERY_HIGH (0x0005)
#define KICKER_GROUNDER (0x0006)
#define KICKER_MOVING (0x0007)
#define KICKER_MAX_HIGH (0x0008)
#define KICKER_WAIT_TIME 3000
#define FINGER_CLOSE (0x0000)
#define FINGER_OPEN (0x0001)
#define FINGER_STOP (0x0002)
#define ARM_CLOSE (0x0000)
#define ARM_LEFT (0x0001)
#define ARM_RIGHT (0x0002)
#define ARM_TOP (0x0004)
#define ARM_ALL (ARM_LEFT | ARM_RIGHT | ARM_TOP)

// motors.h (3-wheel omni)
const double WHEEL_LENGTH = 0.212;
const double WHEEL_RADIUS = 0.057;

// Virtual-key codes used by the demo/remote modes.
#define VK_SPACE 0x20
#define VK_UP 0x26

// --- debug output -----------------------------------------------------------
// The legacy code printf()s every cycle. Route it through a switchable sink.
int behavior_printf(const char * fmt, ...) __attribute__((format(printf, 1, 2)));
bool & behavior_printf_enabled();

}  // namespace musashi_behavior
