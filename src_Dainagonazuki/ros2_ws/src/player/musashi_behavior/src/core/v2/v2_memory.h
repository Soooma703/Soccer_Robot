// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// Ver2 tactics: data types. Everything is in the team frame (+x = opponent
// goal, our goal at x = -FIELD_HEIGHT / 2), like the rest of the strategy.
#pragma once

#include <cmath>
#include <vector>

namespace musashi_behavior
{

struct V2Vec
{
  double x{0.0};
  double y{0.0};
  V2Vec() = default;
  V2Vec(double x_, double y_) : x(x_), y(y_) {}
  V2Vec operator+(const V2Vec & o) const {return {x + o.x, y + o.y};}
  V2Vec operator-(const V2Vec & o) const {return {x - o.x, y - o.y};}
  V2Vec operator*(double k) const {return {x * k, y * k};}
  double norm() const {return std::hypot(x, y);}
  double angle() const {return std::atan2(y, x);}
  V2Vec unit() const
  {
    const double n = norm();
    return n > 1e-9 ? V2Vec(x / n, y / n) : V2Vec(1.0, 0.0);
  }
  V2Vec perp() const {return {-y, x};}
};

inline double v2dot(const V2Vec & a, const V2Vec & b) {return a.x * b.x + a.y * b.y;}
inline double v2dist(const V2Vec & a, const V2Vec & b) {return (a - b).norm();}
inline V2Vec v2polar(double r, double a) {return {r * std::cos(a), r * std::sin(a)};}

// Ver2 roles, broadcast in PlayerState.role with the legacy numbers so the
// set-play code and the team relay keep working.
namespace V2Role
{
const int Attacker = 1;   // Role::Alpha
const int Supporter = 2;  // Role::Beta
const int Blocker = 3;    // Role::Gamma: between the ball and our goal
const int Marker = 4;     // Role::Delta: marks a danger, or rear guard
const int Goalie = 5;
}  // namespace V2Role

// PlayerState.state values used in play by Ver2 robots.
namespace V2State
{
const int Normal = 0;
const int JustKicked = 11;   // kicked within the last second: do not chase your own pass
}  // namespace V2State

struct V2Player
{
  int id{0};
  V2Vec p;
  double heading{0.0};
  int role{0};       // role it broadcast last cycle
  int haveBall{0};
  int state{0};
  bool me{false};
};

// One cycle's view of the game, built from Data.
struct V2World
{
  double now{0.0};            // ms
  int my_id{0};
  V2Vec me;
  double heading{0.0};
  V2Vec vel;
  bool have_ball{false};      // the ball is in my mouth
  bool ball_known{false};
  bool ball_seen_by_me{false};
  V2Vec ball;
  V2Vec ball_vel;
  std::vector<V2Player> field;   // our field players (not the goalie), me included, by id
  std::vector<V2Vec> opps;       // opponents in view
  std::vector<V2Vec> opp_vel;    // their velocities, from frame to frame (same order)
  std::vector<V2Vec> mates_all;  // every teammate position except me (goalie included)
  bool gk_hold{false};           // our goalie has the ball in its mouth
  V2Vec gk;                      // our goalie (when known)
  // field
  double L{22.0}, W{14.0}, gw{2.4}, pa_d{2.25}, pa_w{6.9}, ga_d{0.75}, ga_w{3.9};
};

struct V2Memory
{
  // ball estimate kept between cycles (shared ball fallback)
  bool ball_valid{false};
  V2Vec ball;
  V2Vec ball_vel;
  double ball_time{-1e9};
  V2Vec ball_vel_raw;   // smoothed measured velocity
  // own ball sightings for a straight-line fit (V2_BALL_FIT)
  double bh_t[12]{};
  double bh_x[12]{};
  double bh_y[12]{};
  int bh_n{0};
  // score kept from restarts (for the playing-with-people mode)
  int last_action{-1};
  int kickoffs_seen{0};
  int goal_diff{0};
  // role and slot
  int role{0};
  int slot{-1};
  // supporter target, for hysteresis
  bool support_valid{false};
  V2Vec support;
  // ball holding
  bool holding{false};
  double hold_since{0.0};
  V2Vec gained_at;
  // committed kick: 0 none, 1 shot, 2 pass, 3 clear
  int kick_mode{0};
  double kick_since{0.0};
  double aim_heading{0.0};
  double aim_tol{0.05};
  int kick_power{5};
  double kicked_at{-1e9};
  // restart (set-play Run action) bookkeeping
  int setplay_action{-1};
  double setplay_start{0.0};
  bool setplay_ball_valid{false};
  V2Vec setplay_ball;
  int setplay_samples{0};       // sightings averaged into setplay_ball
  int setplay_moved_n{0};       // cycles in a row the ball looked moved (one noisy sighting is not enough)
  // dribble direction (smoothed)
  bool dribble_valid{false};
  double dribble_dir{0.0};
  // opponents last cycle, for their velocities
  std::vector<V2Vec> prev_opps;
  std::vector<V2Vec> prev_opp_vel;
  double prev_opps_t{-1e9};
};

// Re-read the V2_* tunables from the environment.
void v2_reload_tunables();
bool v2_cmd_ramp();   // Ver2 ramps velocity from its last command (behavior.cpp)

}  // namespace musashi_behavior
