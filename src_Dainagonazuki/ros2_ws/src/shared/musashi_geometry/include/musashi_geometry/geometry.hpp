// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// 2D geometry helpers that replace the binary-only legacy musashi.lib.
// Function names follow the legacy API (muAngle -> angle_to, ...) and the
// behaviour follows the doc comments in 3rdparty/musashi/include/musashi.h.
// Where the header left the behaviour open, the choice is noted below.
#pragma once

#include <cmath>

namespace musashi_geometry
{

constexpr double kPi = M_PI;
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;

// ---------------------------------------------------------------------------
// Vec2: replaces MuPoint / MuVector (same operators, plus a few helpers).
// ---------------------------------------------------------------------------
struct Vec2
{
  double x{0.0};
  double y{0.0};

  constexpr Vec2() = default;
  constexpr Vec2(double x_, double y_) : x(x_), y(y_) {}

  constexpr Vec2 operator+(const Vec2 & o) const {return {x + o.x, y + o.y};}
  constexpr Vec2 operator-(const Vec2 & o) const {return {x - o.x, y - o.y};}
  constexpr Vec2 operator+(double v) const {return {x + v, y + v};}
  constexpr Vec2 operator-(double v) const {return {x - v, y - v};}
  constexpr Vec2 operator*(double v) const {return {x * v, y * v};}
  constexpr Vec2 operator/(double v) const {return {x / v, y / v};}
  constexpr Vec2 operator-() const {return {-x, -y};}
  Vec2 & operator+=(const Vec2 & o) {x += o.x; y += o.y; return *this;}
  Vec2 & operator-=(const Vec2 & o) {x -= o.x; y -= o.y; return *this;}
  Vec2 & operator*=(double v) {x *= v; y *= v; return *this;}
  Vec2 & operator/=(double v) {x /= v; y /= v; return *this;}
};

// Pose2D: replaces the legacy Position (x, y, angle).
struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double angle{0.0};

  constexpr Pose2D() = default;
  constexpr Pose2D(double x_, double y_, double a_ = 0.0) : x(x_), y(y_), angle(a_) {}
  constexpr Vec2 xy() const {return {x, y};}
};

// Polar: replaces MuPolar (distance [m], angle [rad]).
struct Polar
{
  double distance{0.0};
  double angle{0.0};
};

// --- angle normalisation ----------------------------------------------------

// muLimit2PI: wrap to (-pi, pi].
inline double limit_pi(double a)
{
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) {a += 2.0 * kPi;}
  a -= kPi;
  return (a <= -kPi) ? a + 2.0 * kPi : a;
}

// muLimit2Positive: wrap to [0, 2pi).
inline double limit_positive(double a)
{
  a = std::fmod(a, 2.0 * kPi);
  return (a < 0.0) ? a + 2.0 * kPi : a;
}

// muAngleDifference: size of the smaller angle between the two directions,
// in [0, pi]. Legacy callers divide by it and compare it with positive limits,
// and some wrap it in fabs(), so a non-negative value matches all of them.
inline double angle_difference(double a1, double a2)
{
  return std::fabs(limit_pi(a1 - a2));
}

// muAngleBetween: direction half-way between a1 and a2 along the shorter arc.
inline double angle_between(double a1, double a2)
{
  return limit_pi(a2 + limit_pi(a1 - a2) * 0.5);
}

// --- vectors ----------------------------------------------------------------

inline double norm(const Vec2 & v) {return std::hypot(v.x, v.y);}               // muNorm
inline double theta(const Vec2 & v) {return std::atan2(v.y, v.x);}              // muTheta
inline double dot(const Vec2 & a, const Vec2 & b) {return a.x * b.x + a.y * b.y;}  // muDot
inline double cross(const Vec2 & a, const Vec2 & b) {return a.x * b.y - a.y * b.x;}  // muCross
inline double norm2(const Vec2 & a, const Vec2 & b) {return norm(a - b);}       // muNorm2

// muTheta2: signed angle from a to b in (-pi, pi] (callers apply fabs when
// they only need the size).
inline double theta2(const Vec2 & a, const Vec2 & b)
{
  return std::atan2(cross(a, b), dot(a, b));
}

inline Vec2 normalize(const Vec2 & v)  // muNormalize
{
  const double n = norm(v);
  return (n > 0.0) ? v / n : Vec2{};
}

inline Vec2 rotate(const Vec2 & v, double a)
{
  const double c = std::cos(a), s = std::sin(a);
  return {c * v.x - s * v.y, s * v.x + c * v.y};
}

inline Vec2 from_polar(double distance, double angle)
{
  return {distance * std::cos(angle), distance * std::sin(angle)};
}

// --- points -----------------------------------------------------------------

// muDistance
inline double distance(double x1, double y1, double x2, double y2)
{
  return std::hypot(x2 - x1, y2 - y1);
}
inline double distance(const Vec2 & a, const Vec2 & b) {return norm(b - a);}
inline double distance(const Pose2D & a, const Pose2D & b) {return distance(a.xy(), b.xy());}

// muAngle: absolute direction from `from` to `to`; with an offset (usually the
// robot heading) it becomes the direction relative to that heading, wrapped
// to (-pi, pi].
inline double angle_to(double fx, double fy, double tx, double ty, double offset = 0.0)
{
  return limit_pi(std::atan2(ty - fy, tx - fx) - offset);
}
inline double angle_to(const Vec2 & from, const Vec2 & to, double offset = 0.0)
{
  return angle_to(from.x, from.y, to.x, to.y, offset);
}
inline double angle_to(const Pose2D & from, const Pose2D & to, double offset = 0.0)
{
  return angle_to(from.x, from.y, to.x, to.y, offset);
}

// World point -> polar coordinates relative to a robot pose.
inline Polar to_relative_polar(const Pose2D & robot, const Vec2 & world)
{
  return {distance(robot.xy(), world), angle_to(robot.xy(), world, robot.angle)};
}

// Robot-relative polar -> world point.
inline Vec2 from_relative_polar(const Pose2D & robot, const Polar & p)
{
  return robot.xy() + from_polar(p.distance, robot.angle + p.angle);
}

template<typename T>
constexpr T clamp(T v, T lo, T hi) {return v < lo ? lo : (v > hi ? hi : v);}

constexpr double sign(double v) {return (v > 0.0) ? 1.0 : ((v < 0.0) ? -1.0 : 0.0);}

}  // namespace musashi_geometry
