// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// Ver2 tactics (in play only; set-plays stay with the legacy code).
//
//  * Exactly one field player goes for the ball (the Attacker): the one with the
//    shortest estimated time to the ball, with hysteresis. Every robot computes
//    the same answer from the shared team state, so no commander is needed.
//  * The other field players take phase-dependent slots (our ball / loose ball /
//    their ball) by a minimum-cost assignment: Supporter, Blocker, Marker.
//  * With the ball, the Attacker scores shot, pass and dribble and picks the best.
//  * The goalie stands on the bisector of the ball-post angle, moves to the
//    crossing point of a shot and clears slow balls in the penalty area.
//  * The ball position is shared: a robot that cannot see the ball uses a
//    teammate's sighting, then its own memory.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>

#include "../behavior.h"

namespace musashi_behavior
{

namespace
{

constexpr double kRobotR = 0.26;         // robot body radius [m]
const double kVmax = MAX_VELOCITY;     // 2.0 m/s, same as Ver1
constexpr double kOppSpeed = 1.8;        // assumed opponent speed for time estimates
constexpr double kBallDecel = 0.6;       // rolling deceleration assumed for passes [m/s^2]
constexpr double kPi = M_PI;
// Tunables. Defaults are the tuned values; V2_<NAME> environment variables
// override them for parameter sweeps in the arena.
double tun(const char * name, double def)
{
  const char * v = std::getenv(name);
  return v ? std::atof(v) : def;
}
double kGkDepth = tun("V2_GK_DEPTH", 1.3);      // how far the goalie comes off the line [m]
double kShootProb = tun("V2_SHOOT_PROB", 0.08);  // shoot when the rough scoring chance is above this
double kShotDistScale = tun("V2_SHOT_DIST", 8.0);    // [m] decay of the chance beyond 5 m
double kShotMax = tun("V2_SHOT_MAX", 9.0);       // never shoot from further than this [m]
double kKeeperSpeed = tun("V2_KEEPER_SPEED", 1.5);   // assumed opponent keeper speed [m/s]
double kShotSpeed = tun("V2_SHOT_SPEED", 9.0);      // assumed shot ball speed [m/s]
double kBlockMin = tun("V2_BLOCK_MIN", 0.8);    // Blocker distance from the ball [m]
double kBlockMax = tun("V2_BLOCK_MAX", 1.2);
double kPassBias = tun("V2_PASS_BIAS", 0.0);   // added to a pass's value (+ = pass more)
double kPassArrive = tun("V2_PASS_ARRIVE", 2.5);   // ball speed wanted at the receiver [m/s]
double kRestDef = tun("V2_REST_DEF", 3.0);      // Blocker behind the ball in our possession [m]
double kLatency = tun("V2_LATENCY", 0.0);      // sensing+actuation delay we predict over [s]
double kDecide = tun("V2_DECIDE", 0.0);         // 1 = value-based choice (VAEP-like), 0 = rules
double kPassSoft = tun("V2_PASS_SOFT", 0.2);     // [s] how unsure we are about a pass margin
double kShotW = tun("V2_SHOT_W", 2.5);          // rough shot chance -> scoring probability scale
double kReact = tun("V2_REACT", 0.25);         // reaction + latency + position error, as time [s]
double kAmax = tun("V2_AMAX", 3.0);            // acceleration used in arrival times [m/s^2]
double kKin = tun("V2_KIN", 0.0);              // 1 = arrival times with acceleration (proposal 1)
double kPassPow = tun("V2_PASS_POW", 1.0);      // 1 = pick the kick power that is safest (proposal 2)
double kSupport = tun("V2_SUPPORT", 0.0);       // 1 = control x pass x shot support spots (proposal 3)
double kTriangle = tun("V2_TRIANGLE", 0.0);     // 1 = a second support spot in our possession (proposal 5)
double kHandicap = tun("V2_HANDICAP", 0.0);     // 0..1 playing-with-people mode, set by the operator
double kAdapt = tun("V2_ADAPT", 0.0);           // 1 = ease off by itself when ahead on goals
double g_soft = 0.0;                            // handicap in effect this cycle
double kKeepDecay = tun("V2_KEEP_DECAY", 0.85);  // holding on is worth less than moving the ball
}  // namespace

// Re-read the V2_* variables (the arena sets them per team after fork()).
void v2_reload_tunables()
{
  kGkDepth = tun("V2_GK_DEPTH", 1.3);
  kShootProb = tun("V2_SHOOT_PROB", 0.08);
  kShotDistScale = tun("V2_SHOT_DIST", 8.0);
  kShotMax = tun("V2_SHOT_MAX", 9.0);
  kKeeperSpeed = tun("V2_KEEPER_SPEED", 1.5);
  kShotSpeed = tun("V2_SHOT_SPEED", 9.0);
  kBlockMin = tun("V2_BLOCK_MIN", 0.8);
  kBlockMax = tun("V2_BLOCK_MAX", 1.2);
  kPassBias = tun("V2_PASS_BIAS", 0.0);
  kPassArrive = tun("V2_PASS_ARRIVE", 2.5);
  kRestDef = tun("V2_REST_DEF", 3.0);
  kLatency = tun("V2_LATENCY", 0.0);
  kDecide = tun("V2_DECIDE", 0.0);
  kPassSoft = tun("V2_PASS_SOFT", 0.2);
  kShotW = tun("V2_SHOT_W", 2.5);
  kReact = tun("V2_REACT", 0.25);
  kAmax = tun("V2_AMAX", 3.0);
  kKin = tun("V2_KIN", 0.0);
  kPassPow = tun("V2_PASS_POW", 1.0);
  kSupport = tun("V2_SUPPORT", 0.0);
  kTriangle = tun("V2_TRIANGLE", 0.0);
  kHandicap = tun("V2_HANDICAP", 0.0);
  kAdapt = tun("V2_ADAPT", 0.0);
  kKeepDecay = tun("V2_KEEP_DECAY", 0.85);
}

namespace
{

double angdiff(double a, double b) {return musashi_geometry::limit_pi(a - b);}
double clampd(double v, double lo, double hi) {return std::max(lo, std::min(hi, v));}

double seg_dist(const V2Vec & p, const V2Vec & a, const V2Vec & b, double * t_out = nullptr)
{
  const V2Vec ab = b - a;
  const double l2 = v2dot(ab, ab);
  double t = l2 > 1e-12 ? v2dot(p - a, ab) / l2 : 0.0;
  t = clampd(t, 0.0, 1.0);
  if (t_out) {*t_out = t;}
  return v2dist(p, a + ab * t);
}

V2Vec own_goal(const V2World & w) {return {-w.L / 2.0, 0.0};}
V2Vec opp_goal(const V2World & w) {return {w.L / 2.0, 0.0};}

bool in_own_penalty(const V2World & w, const V2Vec & p, double m)
{
  return p.x < -w.L / 2.0 + w.pa_d + m && std::fabs(p.y) < w.pa_w / 2.0 + m;
}

// Field players keep out of our penalty area (the goalie's room).
V2Vec out_of_own_penalty(const V2World & w, V2Vec p, double m = 0.4)
{
  if (in_own_penalty(w, p, m)) {p.x = -w.L / 2.0 + w.pa_d + m;}
  return p;
}

V2Vec out_of_opp_goal_area(const V2World & w, V2Vec p, double m = 0.3)
{
  if (p.x > w.L / 2.0 - w.ga_d - m && std::fabs(p.y) < w.ga_w / 2.0 + m) {
    p.x = w.L / 2.0 - w.ga_d - m;
  }
  return p;
}

V2Vec in_field(const V2World & w, V2Vec p, double m)
{
  p.x = clampd(p.x, -w.L / 2.0 + m, w.L / 2.0 - m);
  p.y = clampd(p.y, -w.W / 2.0 + m, w.W / 2.0 - m);
  return p;
}

// ---------------------------------------------------------------- shot / pass
struct ShotEval
{
  double prob{0.0};   // rough chance of scoring
  double aim{0.0};    // heading to shoot at
  double gap{0.0};    // width of the largest open angle [rad]
};

ShotEval eval_shot(const V2World & w, const V2Vec & from)
{
  ShotEval r;
  const double gx = w.L / 2.0;
  if (from.x > gx - 0.3) {return r;}
  const double g = w.gw / 2.0 - 0.15;   // keep away from the posts
  const double a_lo = std::atan2(-g - from.y, gx - from.x);
  const double a_hi = std::atan2(g - from.y, gx - from.x);
  const double lo = std::min(a_lo, a_hi), hi = std::max(a_lo, a_hi);
  // blocked angular intervals
  std::vector<std::pair<double, double>> blocks;
  const double d_goal = v2dist(from, opp_goal(w));
  for (const auto & o : w.opps) {
    const V2Vec rel = o - from;
    const double d = rel.norm();
    if (d < 0.05 || rel.x < -0.2 || d > d_goal + 0.6) {continue;}
    const double half = std::asin(std::min(1.0, (kRobotR + 0.11) / d));
    const double c = rel.angle();
    blocks.emplace_back(c - half, c + half);
  }
  std::sort(blocks.begin(), blocks.end());
  double best_lo = lo, best_w = 0.0, cur = lo;
  for (const auto & b : blocks) {
    if (b.first > cur) {
      const double e = std::min(b.first, hi);
      if (e - cur > best_w) {best_w = e - cur; best_lo = cur;}
    }
    cur = std::max(cur, b.second);
    if (cur >= hi) {break;}
  }
  if (hi - cur > best_w) {best_w = hi - cur; best_lo = cur;}
  if (best_w <= 0.0) {return r;}
  r.gap = best_w;
  r.aim = best_lo + best_w / 2.0;
  const double gap_deg = best_w * 180.0 / kPi;
  const double dist_f = d_goal < 5.0 ? 1.0 : std::exp(-(d_goal - 5.0) / kShotDistScale);
  r.prob = clampd((gap_deg - 2.0) / 10.0, 0.0, 1.0) * dist_f;
  if (d_goal > kShotMax * (1.0 - 0.4 * g_soft)) {r.prob = 0.0;}
  // A goalie that reacts: can a defender near the goal step into the shot path
  // before the ball gets there? (a real keeper moves; a far shot gives it time)
  const V2Vec aim_pt(gx, from.y + std::tan(r.aim) * (gx - from.x));
  for (const auto & o : w.opps) {
    if (gx - o.x > 3.0) {continue;}
    double t = 0.0;
    const double d = seg_dist(o, from, aim_pt, &t);
    const double t_ball = t * v2dist(from, aim_pt) / kShotSpeed;
    const double reach = 0.35 + kKeeperSpeed * std::max(0.0, t_ball - 0.25);
    r.prob *= clampd((d - reach) / 0.4 + 0.15, 0.05, 1.0);
  }
  return r;
}

// Rolling ball: position after t seconds (constant deceleration).
V2Vec ball_at(const V2Vec & p, const V2Vec & v, double t)
{
  const double s = v.norm();
  if (s < 1e-6) {return p;}
  const double tstop = s / kBallDecel;
  const double tt = std::min(t, tstop);
  return p + v.unit() * (s * tt - 0.5 * kBallDecel * tt * tt);
}

// Earliest point on the ball's path a robot at `from` can reach in time.
// Returns the time; `meet` is where.
// Proposal 1: time for a robot to reach p from rest-or-moving with a top speed
// and an acceleration limit (omni wheels: no turning needed), plus a fixed
// allowance for reaction, latency and position error.
double arrival_time(const V2Vec & from, const V2Vec & vel, const V2Vec & p, double vmax)
{
  const double d = v2dist(from, p);
  if (kKin < 0.5) {return d / vmax + 0.15;}
  const V2Vec u = d > 1e-6 ? (p - from) * (1.0 / d) : V2Vec(1.0, 0.0);
  const double v0 = clampd(v2dot(vel, u), -vmax, vmax);        // speed already towards p
  const double v_side = std::fabs(u.x * vel.y - u.y * vel.x);   // must be braked away
  // accelerate from v0 to vmax, then cruise
  const double t_acc = (vmax - v0) / kAmax;
  const double d_acc = (vmax * vmax - v0 * v0) / (2.0 * kAmax);
  double t;
  if (d <= d_acc) {t = (-v0 + std::sqrt(std::max(0.0, v0 * v0 + 2.0 * kAmax * d))) / kAmax;}
  else {t = t_acc + (d - d_acc) / vmax;}
  return t + v_side / kAmax * 0.5 + kReact;
}

double intercept(const V2Vec & from, const V2Vec & ball, const V2Vec & vel, V2Vec * meet,
  const V2Vec & my_vel = V2Vec())
{
  for (double t = 0.0; t <= 3.0; t += 0.05) {
    const V2Vec p = ball_at(ball, vel, t);
    const double need = arrival_time(from, my_vel, p, MAX_VELOCITY);
    if (need <= t) {
      if (meet) {*meet = p;}
      return t;
    }
  }
  const V2Vec p = ball_at(ball, vel, 3.0);
  if (meet) {*meet = p;}
  return std::max(3.0, v2dist(from, p) / MAX_VELOCITY);
}

// Margin in seconds: how much later than the ball the quickest opponent
// reaches the pass line (negative = it gets there first). v0 = kick speed;
// 0 picks the speed that arrives at kPassArrive.
double pass_margin(const V2World & w, const V2Vec & from, const V2Vec & to, double v0 = 0.0)
{
  const double len = v2dist(from, to);
  if (v0 <= 0.0) {v0 = std::sqrt(kPassArrive * kPassArrive + 2.0 * kBallDecel * len);}
  if (v0 * v0 < 2.0 * kBallDecel * len + 0.25) {return -5.0;}   // would stop short
  // kick scatter: a longer pass drifts sideways more, so opponents get closer
  const double drift = 0.07 * len;
  double margin = 10.0;
  for (const auto & o : w.opps) {
    double t = 0.0;
    const double d = seg_dist(o, from, to, &t);
    const double along = len * t;
    const double disc = std::max(0.0, v0 * v0 - 2.0 * kBallDecel * along);
    const double tb = (v0 - std::sqrt(disc)) / kBallDecel;
    const double reach = std::max(0.0, d - kRobotR - 0.11 - drift * t);
    // pessimistic on purpose: we do not see how opponents move, so assume they
    // are already running at full speed and react at once
    const double to_ = reach / kOppSpeed + 0.2;
    margin = std::min(margin, to_ - tb);
  }
  return margin;
}

// Proposal 2: try each kick power; keep the one with the largest margin whose
// ball still arrives slow enough to be caught (< 4 m/s relative in the sim).
// Returns the margin; *power gets the kicker step.
double best_pass(const V2World & w, const V2Vec & from, const V2Vec & to, int * power)
{
  const double len = v2dist(from, to);
  double best = -10.0;
  int best_p = 1;
  for (int pw = 1; pw <= 5; ++pw) {
    const double v0 = 2.0 * pw;
    const double v_end2 = v0 * v0 - 2.0 * kBallDecel * len;
    if (v_end2 < 0.25) {continue;}                // stops short
    if (std::sqrt(v_end2) > 3.6) {continue;}      // too hard to control
    const double m = pass_margin(w, from, to, v0);
    if (m > best) {best = m; best_p = pw;}
  }
  if (power) {*power = best_p;}
  return best;
}

double nearest_opp(const V2World & w, const V2Vec & p)
{
  double m = 99.0;
  for (const auto & o : w.opps) {m = std::min(m, v2dist(o, p));}
  return m;
}

// ---- possession value (VAEP-like, hand-made instead of learned) ----
// How likely a team scores soon when it has the ball at p (team frame, +x =
// the goal it attacks), from the geometry alone: the angle of the goal mouth
// and the distance. Opponents are left out on purpose so the value does not
// flicker with noisy obstacle positions.
double possession_value(const V2World & w, const V2Vec & p)
{
  const V2Vec g(w.L / 2.0, 0.0);
  const double a1 = std::atan2(w.gw / 2.0 - p.y, g.x - p.x);
  const double a2 = std::atan2(-w.gw / 2.0 - p.y, g.x - p.x);
  const double open_deg = std::fabs(a1 - a2) * 180.0 / kPi;
  const double d = v2dist(p, g);
  const double geom = clampd((open_deg - 2.0) / 25.0, 0.0, 1.0) * std::exp(-std::max(0.0, d - 4.0) / 6.0);
  return 0.02 + 0.35 * geom;
}
// The same for the opponents if they win the ball at p.
double danger_value(const V2World & w, const V2Vec & p)
{
  return possession_value(w, V2Vec(-p.x, p.y));
}
double sigmoid(double x) {return 1.0 / (1.0 + std::exp(-x));}

int pass_power(double dist)
{
  const double v0 = std::sqrt(kPassArrive * kPassArrive + 2.0 * kBallDecel * dist);
  return static_cast<int>(clampd(std::round(v0 / 2.0), 1.0, 5.0));   // sim: 2 m/s per step
}

// ---------------------------------------------------------------- roles
struct Danger
{
  V2Vec p;
  double score;
};

// Opponents ranked by how dangerous they are without the ball (the one on the
// ball is the Attacker's and the Blocker's business).
std::vector<Danger> dangers(const V2World & w)
{
  std::vector<Danger> out;
  if (w.opps.empty()) {return out;}
  int carrier = -1;
  double cd = 1e9;
  if (w.ball_known) {
    for (size_t i = 0; i < w.opps.size(); ++i) {
      const double d = v2dist(w.opps[i], w.ball);
      if (d < cd) {cd = d; carrier = static_cast<int>(i);}
    }
    if (cd > 1.0) {carrier = -1;}
  }
  for (size_t i = 0; i < w.opps.size(); ++i) {
    if (static_cast<int>(i) == carrier) {continue;}
    const V2Vec & o = w.opps[i];
    if (o.x > 2.0 && (!w.ball_known || o.x > w.ball.x + 3.0)) {continue;}   // far up our attack
    double s = -v2dist(o, own_goal(w));
    if (w.ball_known && o.x > w.ball.x + 2.0) {s -= 3.0;}
    out.push_back({o, s});
  }
  std::sort(out.begin(), out.end(), [](const Danger & a, const Danger & b) {return a.score > b.score;});
  return out;
}

V2Vec mark_point(const V2World & w, const V2Vec & o)
{
  V2Vec p = o + (own_goal(w) - o).unit() * 0.75;
  if (w.ball_known) {p = p + (w.ball - o).unit() * 0.3;}
  return p;
}

enum Phase {Ours, Loose, Theirs};

V2Vec support_spot(const V2World & w, const V2Memory & m, const V2Vec & avoid_from,
  const V2Vec * avoid2 = nullptr)
{
  double best = -1e9;
  V2Vec best_p(w.ball.x - 2.0, 0.0);
  for (double dx = -1.0; dx <= 6.01; dx += 0.5) {
    for (double y = -w.W / 2.0 + 1.0; y <= w.W / 2.0 - 0.99; y += 0.5) {
      V2Vec p(w.ball.x + dx, y);
      if (p.x > w.L / 2.0 - 1.0 || p.x < -w.L / 2.0 + w.pa_d + 0.5) {continue;}
      if (p.x > w.L / 2.0 - w.pa_d - 0.2 && std::fabs(p.y) < w.pa_w / 2.0) {continue;}
      const double d = v2dist(p, w.ball);
      if (d < 2.0 || d > 8.0) {continue;}
      if (v2dist(p, avoid_from) < 2.0) {continue;}   // stay apart from the Attacker
      double s;
      if (avoid2) {
        // second option: keep away from the first and off its line from the ball
        if (v2dist(p, *avoid2) < 2.5) {continue;}
        const V2Vec a = (*avoid2 - w.ball).unit(), b = (p - w.ball).unit();
        if (v2dot(a, b) > 0.8) {continue;}   // a different angle, not behind the first
      }
      if (kSupport > 0.5) {
        // Proposal 3 (simple OBSO): P(we get there first) x P(pass arrives) x value there
        double t_opp = 9.0;
        for (const auto & o : w.opps) {t_opp = std::min(t_opp, v2dist(o, p) / kOppSpeed + 0.15);}
        double t_us = 9.0;
        for (const auto & q : w.field) {
          if (v2dist(q.p, avoid_from) < 0.3) {continue;}   // the Attacker stays on the ball
          t_us = std::min(t_us, arrival_time(q.p, V2Vec(), p, kVmax));
        }
        const double p_ctrl = sigmoid((t_opp - t_us) / 0.4);
        const double p_pass = sigmoid(best_pass(w, w.ball, p, nullptr) / 0.25);
        const double value = possession_value(w, p) + 0.5 * eval_shot(w, p).prob;
        s = p_ctrl * p_pass * value - 0.01 * std::fabs(d - 4.0);
      } else {
        const double lane = clampd(pass_margin(w, w.ball, p), -1.0, 1.5);
        const double open = clampd(nearest_opp(w, p), 0.0, 3.0);
        const double shot = eval_shot(w, p).prob;
        s = 1.2 * shot + 0.6 * lane + 0.3 * open - 0.15 * std::fabs(d - 4.0) + 0.05 * dx;
      }
      if (m.support_valid && v2dist(p, m.support) < 0.8) {s += kSupport > 0.5 ? 0.02 : 0.25;}   // hysteresis
      if (s > best) {best = s; best_p = p;}
    }
  }
  return best_p;
}

}  // namespace

// ================================================================= motion
void Behavior::v2GoTo(Data & data, const V2World & w, V2Vec target, double heading, double vmax,
  bool avoid_ball)
{
  target = in_field(w, target, -0.3);
  vmax = std::min(vmax, kVmax * (1.0 - 0.4 * g_soft));   // playing with people: slower
  const V2Vec e = target - w.me;
  const double d = e.norm();
  double speed = std::min({vmax, std::sqrt(2.0 * 2.5 * d), 3.0 * d});
  if (d < 0.02) {speed = 0.0;}
  V2Vec v = e.unit() * speed;

  // steer around robots (and the ball when asked) that are in the way
  auto steer = [&](const V2Vec & o, double radius) {
      const V2Vec rel = o - w.me;
      const double r = rel.norm();
      if (r < 0.01 || r > 1.6) {return;}
      const V2Vec u = e.unit();
      const double ahead = v2dot(rel, u);
      if (ahead > 0.0 && d > r - 0.3) {
        const double lat = u.x * rel.y - u.y * rel.x;   // + = obstacle on the left
        if (std::fabs(lat) < radius) {
          const double k = (radius - std::fabs(lat)) / radius * (1.6 - r) / 1.6;
          v = v + u.perp() * (lat > 0 ? -1.0 : 1.0) * (1.6 * k * std::max(speed, 0.5));
        }
      }
      if (r < radius) {v = v - rel.unit() * ((radius - r) * 2.5);}
    };
  for (const auto & o : w.opps) {
    if (!avoid_ball && w.ball_known && v2dist(o, w.ball) < 0.7) {continue;}   // duel: go in
    steer(o, 0.7);
  }
  for (const auto & o : w.mates_all) {steer(o, 0.7);}
  if (avoid_ball && w.ball_known) {steer(w.ball, 0.55);}

  if (v.norm() > vmax) {v = v.unit() * vmax;}
  const V2Vec vb = V2Vec(std::cos(-w.heading) * v.x - std::sin(-w.heading) * v.y,
    std::sin(-w.heading) * v.x + std::cos(-w.heading) * v.y);
  const double omega_cap = w.have_ball ? 2.5 : MAX_OMEGA;
  const double omega = clampd(4.0 * angdiff(heading, w.heading), -omega_cap, omega_cap);
  move(vb.norm(), vb.angle(), omega);
  data.moveto_position.x = target.x;
  data.moveto_position.y = target.y;
  data.moveto_position.angle = heading;
}

void Behavior::v2Kick(Data & data, int power)
{
  hardware.kicker.power = power;
  data.hardware.variablekicker.height = KICKER_VERY_LOW;   // along the ground
  v2.kicked_at = muGetTickCount();
  v2.kick_mode = 0;
}

// ================================================================= restarts
// The legacy set-play code leaves a Run action only from the kicking side's
// own logic, and the goalie never does (goalieRun has no exit), so after an
// opponent kick-off the goalie kept the set-play behaviour for the rest of the
// play. MSL: the ball is in play once it has moved, or 10 s after the start.
void Behavior::v2SetPlayExit(Data & data)
{
  // Keep score from the restarts: the team that conceded kicks off.
  if (data.action != v2.last_action) {
    if (data.action == Action::Position::MyKickOff || data.action == Action::Position::OppKickOff) {
      if (v2.kickoffs_seen > 0) {v2.goal_diff += data.action == Action::Position::OppKickOff ? 1 : -1;}
      ++v2.kickoffs_seen;
    }
    v2.last_action = data.action;
  }
  const bool run = data.action >= Action::Run::MyKickOff && data.action <= Action::Run::OppPenaltyKick;
  if (!run) {
    v2.setplay_action = -1;
    return;
  }
  bool seen = data.ball.distance >= 0.0;
  V2Vec b(data.ball.position.x, data.ball.position.y);
  if (!seen) {
    for (const auto & t : data.teammates) {
      if (t.available && t.ball.distance >= 0.0) {
        seen = true;
        b = V2Vec(t.ball.position.x, t.ball.position.y);
        break;
      }
    }
  }
  const double now = muGetTickCount();
  if (v2.setplay_action != data.action) {
    v2.setplay_action = data.action;
    v2.setplay_start = now;
    v2.setplay_ball_valid = seen;
    v2.setplay_ball = b;
    return;
  }
  if (!v2.setplay_ball_valid && seen) {
    v2.setplay_ball_valid = true;
    v2.setplay_ball = b;
  }
  const bool moved = v2.setplay_ball_valid && seen && v2dist(b, v2.setplay_ball) > 0.5;
  if (moved || now - v2.setplay_start > 10000.0) {
    data.action = Action::InPlay;
    data.state = State::Init;
    v2.setplay_action = -1;
  }
}

// ================================================================= main
void Behavior::v2Run(Data & data)
{
  g_soft = clampd(kHandicap + (kAdapt > 0.5 ? 0.3 * std::max(0, v2.goal_diff - 1) : 0.0), 0.0, 1.0);
  V2World w;
  w.now = muGetTickCount();
  w.my_id = data.id;
  w.me = V2Vec(data.position.x, data.position.y);
  w.heading = data.position.angle;
  w.vel = V2Vec(data.speed.x, data.speed.y);
  w.have_ball = data.haveBall != 0;
  w.L = FIELD_HEIGHT;
  w.W = FIELD_WIDTH;
  w.gw = GOAL_WIDTH;
  w.pa_d = PENALTY_AREA_HEIGHT;
  w.pa_w = PENALTY_AREA_WIDTH;
  w.ga_d = GOAL_AREA_HEIGHT;
  w.ga_w = GOAL_AREA_WIDTH;

  // --- ball: own sighting, else the closest teammate's, else memory ---
  if (data.ball.distance >= 0.0) {
    w.ball_known = w.ball_seen_by_me = true;
    w.ball = V2Vec(data.ball.position.x, data.ball.position.y);
    const V2Vec raw_vel(data.ball.speed.x, data.ball.speed.y);
    // smooth the measured velocity unless it jumps (a kick, a bounce)
    const bool fresh = v2.ball_valid && w.now - v2.ball_time < 300.0;
    w.ball_vel = (fresh && v2dist(raw_vel, v2.ball_vel_raw) < 1.5) ?
      v2.ball_vel_raw * 0.5 + raw_vel * 0.5 : raw_vel;
    v2.ball_vel_raw = w.ball_vel;
    // what we see is old: look where the ball is now (not for a ball we hold)
    if (data.haveBall == 0 && w.ball_vel.norm() > 0.5) {
      w.ball = ball_at(w.ball, w.ball_vel, kLatency);
    }
  } else {
    double best = 1e9;
    for (const auto & t : data.teammates) {
      if (t.available && t.ball.distance >= 0.0 && t.ball.distance < best) {
        best = t.ball.distance;
        w.ball_known = true;
        w.ball = V2Vec(t.ball.position.x, t.ball.position.y);
        w.ball_vel = V2Vec();
      }
    }
    if (!w.ball_known && v2.ball_valid && w.now - v2.ball_time < 3000.0) {
      w.ball_known = true;
      const double dt = std::min(1.0, (w.now - v2.ball_time) / 1000.0);
      w.ball = v2.ball + v2.ball_vel * dt;
    }
  }
  if (w.ball_known && (w.ball_seen_by_me || data.ball.distance < 0.0)) {
    if (w.ball_seen_by_me || !v2.ball_valid || w.now - v2.ball_time > 200.0) {
      v2.ball_valid = true;
      v2.ball = w.ball;
      v2.ball_vel = w.ball_vel;
      v2.ball_time = w.now;
    }
  }

  // --- players ---
  for (const auto & t : data.teammates) {
    if (!t.available) {continue;}
    w.mates_all.push_back(V2Vec(t.position.x, t.position.y));
    if (t.role == Role::Goalie) {continue;}
    V2Player p;
    p.id = t.id;
    p.p = V2Vec(t.position.x, t.position.y);
    p.heading = t.position.angle;
    p.role = t.role;
    p.haveBall = t.haveBall;
    p.state = t.state;
    w.field.push_back(p);
  }
  if (data.role != Role::Goalie) {
    V2Player me;
    me.id = data.id;
    me.p = w.me;
    me.heading = w.heading;
    me.role = v2.role;
    me.haveBall = data.haveBall;
    me.state = (w.now - v2.kicked_at < 1000.0) ? V2State::JustKicked : V2State::Normal;
    me.me = true;
    w.field.push_back(me);
  }
  std::sort(w.field.begin(), w.field.end(),
    [](const V2Player & a, const V2Player & b) {return a.id < b.id;});
  for (const auto & o : data.obstacles) {
    if (o.distance <= 0.0) {continue;}
    const V2Vec p(o.position.x, o.position.y);
    bool mate = false;
    for (const auto & m : w.mates_all) {mate = mate || v2dist(m, p) < 0.3;}
    if (!mate) {w.opps.push_back(p);}
  }

  hardware.finger = FINGER_CLOSE;
  if (!w.have_ball) {v2.holding = false;}
  data.state = (w.now - v2.kicked_at < 1000.0) ? V2State::JustKicked : V2State::Normal;

  if (data.role == Role::Goalie) {v2Goalie(data, w);} else {v2FieldPlayer(data, w);}
}

// ================================================================= field player
void Behavior::v2FieldPlayer(Data & data, const V2World & w)
{
  if (!w.ball_known) {
    // nobody knows where the ball is: spread out over our half and look
    const double ys[4] = {-3.0, 3.0, 0.0, -1.0};
    int k = 0;
    for (size_t i = 0; i < w.field.size(); ++i) {if (w.field[i].me) {k = static_cast<int>(i);}}
    v2GoTo(data, w, V2Vec(-2.0 - k, ys[k % 4]), (V2Vec(0, 0) - w.me).angle(), kVmax, false);
    data.role = v2.role = (k == 0) ? V2Role::Attacker : V2Role::Supporter;
    return;
  }

  // --- who goes for the ball: shortest time to it, with hysteresis ---
  auto eta = [&](const V2Player & p) {
      V2Vec bp;
      double t = intercept(p.p, w.ball, w.ball_vel, &bp);
      t += 0.4 * std::fabs(angdiff((bp - p.p).angle(), p.heading)) / kPi;
      if (p.p.x > bp.x + 0.3) {t += 0.4;}           // must go round the ball
      if (p.role == V2Role::Attacker) {t -= 0.35;}
      if (p.haveBall) {t -= 3.0;}
      if (p.state == V2State::JustKicked) {t += 1.5;}  // don't chase your own pass
      return t;
    };
  int att = -1;
  double best = 1e9;
  for (size_t i = 0; i < w.field.size(); ++i) {
    const double t = eta(w.field[i]);
    if (t < best - 1e-9) {best = t; att = static_cast<int>(i);}
  }
  double opp_eta = 1e9;
  for (const auto & o : w.opps) {opp_eta = std::min(opp_eta, v2dist(o, w.ball) / kOppSpeed);}
  bool we_hold = false, they_hold = false;
  for (const auto & p : w.field) {we_hold = we_hold || p.haveBall;}
  double our_near = 1e9;
  for (const auto & p : w.field) {our_near = std::min(our_near, v2dist(p.p, w.ball));}
  for (const auto & o : w.opps) {they_hold = they_hold || (v2dist(o, w.ball) < 0.45 && our_near > 0.45);}
  Phase phase = Loose;
  if (we_hold || (!they_hold && best + 0.35 < opp_eta - 0.4)) {phase = Ours;}
  else if (they_hold) {phase = Theirs;}

  // --- slots for the others ---
  std::vector<int> slot_roles;
  if (phase == Ours) {slot_roles = {V2Role::Supporter, V2Role::Blocker, V2Role::Marker};}
  else {slot_roles = {V2Role::Blocker, V2Role::Supporter, V2Role::Marker};}
  std::vector<int> others;
  for (size_t i = 0; i < w.field.size(); ++i) {if (static_cast<int>(i) != att) {others.push_back(static_cast<int>(i));}}
  slot_roles.resize(std::min(slot_roles.size(), others.size()));

  const auto dl = dangers(w);
  const V2Vec attacker_pos = att >= 0 ? w.field[att].p : w.ball;
  auto slot_target = [&](int role) -> V2Vec {
      const double dist_goal = v2dist(w.ball, own_goal(w));
      switch (role) {
        case V2Role::Blocker:
          if (phase == Ours) {
            // rest defence: behind the Attacker on the ball-goal line, ready for a turnover
            return out_of_own_penalty(w, w.ball + (own_goal(w) - w.ball).unit() * kRestDef, 0.8);
          } else {
            const double d = clampd(dist_goal * 0.15, kBlockMin, kBlockMax);   // close: block the shot
            return out_of_own_penalty(w, w.ball + (own_goal(w) - w.ball).unit() * d);
          }
        case V2Role::Marker:
          if (phase == Ours) {
            if (kTriangle > 0.5 && w.ball.x > -2.0) {
              // Proposal 5: a second pass option at another angle, so the ball
              // carrier always has two (a triangle)
              const V2Vec first = support_spot(w, v2, attacker_pos);
              return support_spot(w, v2, attacker_pos, &first);
            }
            return out_of_own_penalty(w, V2Vec(std::min(w.ball.x - 7.0, -3.0), -0.25 * w.ball.y), 0.8);
          } else {
            const size_t k = (phase == Theirs && dl.size() >= 2) ? 1 : 0;
            if (dl.size() > k) {return out_of_own_penalty(w, mark_point(w, dl[k].p));}
            return out_of_own_penalty(w, V2Vec(-w.L / 2.0 + w.pa_d + 1.5, w.ball.y > 0 ? -1.5 : 1.5));
          }
        default:  // Supporter
          if (phase == Ours) {return support_spot(w, v2, attacker_pos);}
          if (phase == Theirs && !dl.empty()) {return out_of_own_penalty(w, mark_point(w, dl[0].p));}
          {
            const V2Vec back = (own_goal(w) - w.ball).unit();
            const double side = w.ball.y > 0 ? -1.0 : 1.0;
            return out_of_own_penalty(w, w.ball + back * 2.2 + V2Vec(0.0, side * 1.0));
          }
      }
    };
  std::vector<V2Vec> targets;
  for (int r : slot_roles) {targets.push_back(slot_target(r));}

  // minimum total distance assignment (at most 3! = 6 permutations), hysteresis on the old role
  std::vector<int> perm(others.size());
  for (size_t i = 0; i < perm.size(); ++i) {perm[i] = static_cast<int>(i);}
  std::vector<int> best_perm = perm;
  double best_cost = 1e18;
  do {
    double c = 0.0;
    for (size_t s = 0; s < slot_roles.size(); ++s) {
      const V2Player & p = w.field[others[perm[s]]];
      c += v2dist(p.p, targets[s]);
      if (p.role == slot_roles[s]) {c -= 0.8;}
    }
    if (c < best_cost - 1e-9) {best_cost = c; best_perm = perm;}
  } while (std::next_permutation(perm.begin(), perm.end()));

  int my_index = -1;
  for (size_t i = 0; i < w.field.size(); ++i) {if (w.field[i].me) {my_index = static_cast<int>(i);}}
  if (my_index == att) {
    data.role = v2.role = V2Role::Attacker;
    v2Attacker(data, w);
    return;
  }
  v2.kick_mode = 0;
  for (size_t s = 0; s < slot_roles.size(); ++s) {
    if (others[best_perm[s]] != my_index) {continue;}
    data.role = v2.role = slot_roles[s];
    if (slot_roles[s] == V2Role::Supporter && phase == Ours) {
      v2.support_valid = true;
      v2.support = targets[s];
    }
    const double face = (w.ball - targets[s]).angle();
    v2GoTo(data, w, targets[s], face, kVmax, true);
    return;
  }
  // more field players than slots (should not happen with 5 robots): cover
  data.role = v2.role = V2Role::Marker;
  v2GoTo(data, w, out_of_own_penalty(w, V2Vec(-5.0, 0.0)), (w.ball - w.me).angle(), kVmax, true);
}

// ================================================================= attacker
void Behavior::v2Attacker(Data & data, const V2World & w)
{
  const V2Vec goal = opp_goal(w);
  if (!w.have_ball) {
    v2.kick_mode = 0;
    // approach: from behind the ball, facing the goal, unless an opponent is on it
    V2Vec bp;
    intercept(w.me, w.ball, w.ball_vel, &bp);
    const V2Vec rel = bp - w.me;
    const double d = rel.norm();
    const V2Vec D = (goal - bp).unit();
    const bool contested = nearest_opp(w, bp) < 0.7;
    const bool behind = v2dot(rel.unit(), D) > std::cos(55.0 * kPi / 180.0);
    if (contested && g_soft > 0.3 && nearest_opp(w, bp) < 0.45) {
      // playing with people: close the way to our goal and wait, do not barge in
      const V2Vec guard = bp + (own_goal(w) - bp).unit() * (0.6 + 0.6 * g_soft);
      v2GoTo(data, w, guard, rel.angle(), kVmax, true);
      return;
    }
    if (behind || contested || d < 0.45 || w.ball_vel.norm() > 1.5) {
      const double v = d > 1.2 ? kVmax : 0.9 + 0.9 * d;
      v2GoTo(data, w, bp, rel.angle(), v, false);
    } else {
      V2Vec target = bp - D * 0.7;
      if (seg_dist(bp, w.me, target) < 0.5) {
        const double side = (D.x * (w.me - bp).y - D.y * (w.me - bp).x) > 0 ? 1.0 : -1.0;
        target = bp + D.perp() * (side * 0.8) - D * 0.3;
      }
      v2GoTo(data, w, target, rel.angle(), kVmax, false);
    }
    return;
  }

  // ---------------- holding the ball ----------------
  if (!v2.holding) {
    v2.holding = true;
    v2.hold_since = w.now;
    v2.gained_at = w.me;
    v2.dribble_valid = false;
    v2.kick_mode = 0;
  }
  const double held_s = (w.now - v2.hold_since) / 1000.0;
  const double dribbled = v2dist(w.me, v2.gained_at);

  // a committed kick: turn to the aim, then kick
  if (v2.kick_mode != 0) {
    // heading by the time the command acts (we are still turning)
    const double err = angdiff(v2.aim_heading, w.heading + data.odometry.omega * kLatency);
    const double since = (w.now - v2.kick_since) / 1000.0;
    if (std::fabs(err) < v2.aim_tol || (since > 1.5 && std::fabs(err) < 3.0 * v2.aim_tol)) {
      v2Kick(data, v2.kick_power);
      stop();
      return;
    }
    if (since > 2.0) {v2.kick_mode = 0;}  // could not turn in time: decide again
    else {
      const double omega = clampd(4.0 * err, -2.5, 2.5);
      move(0.15, 0.0, omega);
      return;
    }
  }

  // decide: shoot, pass or dribble
  const ShotEval shot = eval_shot(w, w.me);
  const double d_goal = v2dist(w.me, goal);
  double press = 99.0;
  for (const auto & o : w.opps) {press = std::min(press, v2dist(o, w.me));}

  int pass_to = -1;
  double pass_val = -1e9;
  V2Vec pass_pt;
  int pass_pw = 1;
  for (size_t i = 0; i < w.field.size(); ++i) {
    const V2Player & m = w.field[i];
    if (m.me) {continue;}
    const double len = v2dist(w.me, m.p);
    if (len < 1.5 || len > 9.0) {continue;}
    if (m.p.x < w.me.x - 3.0 && press > 1.0) {continue;}   // no long back passes unless pressed
    // feet pass, or a lead pass into the space in front of the receiver
    const V2Vec fwd = (goal - m.p).unit();
    for (int k = 0; k < 2; ++k) {
      const V2Vec pt = in_field(w, m.p + fwd * (0.8 * k), -0.5);
      int pw = pass_power(v2dist(w.me, pt));
      const double margin = kPassPow > 0.5 ? best_pass(w, w.me, pt, &pw) : pass_margin(w, w.me, pt);
      if (margin < 0.15) {continue;}
      const double open = clampd(nearest_opp(w, pt), 0.0, 3.0);
      const double val = 0.7 * eval_shot(w, pt).prob + 0.12 * (pt.x - w.me.x) / 3.0 +
        0.1 * open / 3.0 + 0.1 * clampd(margin, 0.0, 1.0) + kPassBias + 0.3 * g_soft;
      if (val > pass_val) {pass_val = val; pass_to = static_cast<int>(i); pass_pt = pt; pass_pw = pw;}
    }
  }

  auto commit = [&](int mode, double aim, double tol, int power) {
      v2.kick_mode = mode;
      v2.kick_since = w.now;
      v2.aim_heading = aim;
      v2.aim_tol = tol;
      v2.kick_power = power;
    };
  const bool must_release = dribbled > 2.5 || held_s > 6.0;   // MSL: no dribbling over 3 m
  if (kDecide > 0.5) {
    // Each option is worth: chance it works x value of the new state
    //   - chance it fails x the opponents' value where they get the ball.
    const double v_here = possession_value(w, w.me);
    const double d_here = danger_value(w, w.me);
    // shot: a miss mostly gives the opponents a goal kick far from our goal
    const double p_goal = clampd(kShotW * shot.prob, 0.0, 0.9);
    const double v_shot = p_goal - (1.0 - p_goal) * danger_value(w, goal) +
      (shot.prob > 0.0 ? 0.0 : -1.0);
    // pass: success from the time margin, less sure for long or noisy passes
    double v_pass = -1.0;
    int pv_to = -1;
    V2Vec pv_pt;
    for (size_t i = 0; i < w.field.size(); ++i) {
      const V2Player & m = w.field[i];
      if (m.me) {continue;}
      const double len0 = v2dist(w.me, m.p);
      if (len0 < 1.5 || len0 > 10.0) {continue;}
      const V2Vec fwd = (goal - m.p).unit();
      for (int k = 0; k < 3; ++k) {
        const V2Vec pt = in_field(w, m.p + fwd * (0.7 * k), -0.5);
        const double len = v2dist(w.me, pt);
        const double margin = pass_margin(w, w.me, pt);
        const double p_ok = sigmoid((margin - 0.1) / kPassSoft) * std::exp(-std::pow(len / 12.0, 2.0)) *
          (k == 0 ? 1.0 : 0.92 - 0.04 * k);   // a lead pass needs the receiver to run on
        const V2Vec lose_at = w.me + (pt - w.me) * 0.5;
        const double v = p_ok * possession_value(w, pt) - (1.0 - p_ok) * danger_value(w, lose_at) + kPassBias;
        if (v > v_pass) {v_pass = v; pv_to = static_cast<int>(i); pv_pt = pt;}
      }
    }
    // keep the ball: dribble on, with a risk of losing it here under pressure
    const double p_keep = must_release ? 0.0 : clampd((press - 0.5) / 1.5, 0.1, 0.95);
    const double v_keep = p_keep * kKeepDecay * v_here - (1.0 - p_keep) * d_here;
    // kDecide 2: shoot by the rule (a clear sight of goal), value only for the rest
    const bool rule_shot = shot.prob > kShootProb || (d_goal < 6.0 && shot.gap > 4.0 * kPi / 180.0);
    const bool take_shot = kDecide > 1.5 ? rule_shot : (v_shot >= v_pass && v_shot >= v_keep);
    if (take_shot) {
      commit(1, shot.aim, std::max(0.03, shot.gap / 4.0), KICKER_MAX_POWER);
    } else if (pv_to >= 0 && v_pass >= v_keep) {
      commit(2, (pv_pt - w.me).angle(), 0.06, pass_power(v2dist(w.me, pv_pt)));
    } else if (must_release) {
      // nothing good: clear it away from our goal, towards the side with room
      commit(3, (goal - w.me).angle(), 0.15, KICKER_MAX_POWER);
    }
  } else if (shot.prob > kShootProb || (d_goal < 6.0 && shot.gap > 4.0 * kPi / 180.0)) {
    commit(1, shot.aim, std::max(0.03, shot.gap / 4.0), KICKER_MAX_POWER);
  } else if (pass_to >= 0 && (pass_val > 0.45 + shot.prob || press < 1.0 || must_release)) {
    commit(2, (pass_pt - w.me).angle(), 0.06, pass_pw);
  } else if (must_release) {
    if (shot.prob > 0.02) {commit(1, shot.aim, std::max(0.03, shot.gap / 4.0), KICKER_MAX_POWER);}
    else {commit(3, (goal - w.me).angle(), 0.15, KICKER_MAX_POWER);}
  }
  if (v2.kick_mode != 0) {
    move(0.0, 0.0, clampd(4.0 * angdiff(v2.aim_heading, w.heading), -2.5, 2.5));
    return;
  }

  // dribble: the free direction closest to the goal direction
  const double gdir = (goal - w.me).angle();
  double best_s = -1e9, best_dir = gdir;
  for (int k = -6; k <= 6; ++k) {
    const double a = gdir + k * 15.0 * kPi / 180.0;
    const V2Vec end = w.me + v2polar(1.5, a);
    double clear = 1.5;
    for (const auto & o : w.opps) {clear = std::min(clear, seg_dist(o, w.me, end));}
    double s = std::cos(angdiff(a, gdir)) + 0.8 * clear / 1.5;
    if (std::fabs(end.y) > w.W / 2.0 - 0.6 || end.x > w.L / 2.0 - 0.6) {s -= 2.0;}
    if (end.x > w.L / 2.0 - w.ga_d - 0.3 && std::fabs(end.y) < w.ga_w / 2.0 + 0.3) {s -= 1.0;}
    if (v2.dribble_valid && std::fabs(angdiff(a, v2.dribble_dir)) < 0.3) {s += 0.2;}
    if (s > best_s) {best_s = s; best_dir = a;}
  }
  v2.dribble_valid = true;
  v2.dribble_dir = best_dir;
  const V2Vec target = out_of_opp_goal_area(w, w.me + v2polar(1.0, best_dir));
  v2GoTo(data, w, target, best_dir, 1.3, false);
}

// ================================================================= goalie
void Behavior::v2Goalie(Data & data, const V2World & w)
{
  data.role = Role::Goalie;
  const double gx = -w.L / 2.0;
  const double post = w.gw / 2.0;
  if (!w.ball_known) {
    v2GoTo(data, w, V2Vec(gx + 0.4, 0.0), 0.0, kVmax, false);
    return;
  }
  const V2Vec b = w.ball;
  const V2Vec bv = w.ball_vel;

  // clear: a slow ball in our penalty area that we reach first
  double opp_eta = 1e9;
  for (const auto & o : w.opps) {opp_eta = std::min(opp_eta, v2dist(o, b) / kOppSpeed);}
  const double my_eta = v2dist(w.me, b) / kVmax;
  if (w.have_ball || v2.kick_mode == 3) {
    if (!w.have_ball) {v2.kick_mode = 0;}
    else {
      // kick toward the side-forward direction with the most room
      double best_s = -1e9, best_a = 0.0;
      for (int k = -4; k <= 4; ++k) {
        const double a = k * 15.0 * kPi / 180.0;
        const V2Vec end = w.me + v2polar(4.0, a);
        double clear = 3.0;
        for (const auto & o : w.opps) {clear = std::min(clear, seg_dist(o, w.me, end));}
        const double s = clear + 0.3 * std::cos(a) + (std::fabs(end.y) > w.W / 2.0 ? -3.0 : 0.0);
        if (s > best_s) {best_s = s; best_a = a;}
      }
      const double err = angdiff(best_a, w.heading);
      if (std::fabs(err) < 0.12) {v2Kick(data, KICKER_MAX_POWER); stop();}
      else {move(0.0, 0.0, clampd(4.0 * err, -3.0, 3.0));}
      v2.kick_mode = 3;
      return;
    }
  }
  if (in_own_penalty(w, b, -0.2) && bv.norm() < 0.8 && my_eta < opp_eta - 0.3) {
    v2GoTo(data, w, b, (b - w.me).angle(), kVmax, false);
    return;
  }

  // a shot coming: step onto its path (the nearest point of it), inside the goal mouth
  if (bv.x < -1.0) {
    const double t = (gx - b.x) / bv.x;
    const double yc = b.y + bv.y * t;
    if (t > 0.0 && t < 3.0 && std::fabs(yc) < post + 0.4) {
      const V2Vec cross(gx, yc);
      double tp = 0.0;
      seg_dist(w.me, b, cross, &tp);
      V2Vec p = b + (cross - b) * tp;
      p.x = std::max(p.x, gx + 0.25);
      p.y = clampd(p.y, -post, post);
      v2GoTo(data, w, p, (b - w.me).angle(), kVmax, false);
      return;
    }
  }

  // stand on the bisector of the angle the ball sees the posts at
  const V2Vec p1(gx, -post), p2(gx, post);
  const V2Vec bis = ((p1 - b).unit() + (p2 - b).unit()).unit();
  // where the bisector meets the goal line
  double t_line = (std::fabs(bis.x) > 1e-6) ? (gx - b.x) / bis.x : 0.0;
  const V2Vec on_line = b + bis * t_line;
  const double dist_b = v2dist(b, V2Vec(gx, 0.0));
  // come out to narrow the angle; less when the ball is wide or very close
  const double depth = clampd(0.4 + 0.12 * dist_b, 0.4, kGkDepth) * std::max(0.3, std::fabs(bis.x));
  V2Vec target = on_line + (b - on_line).unit() * depth;
  target.x = std::max(target.x, gx + 0.25);
  target.y = clampd(target.y, -post, post);
  v2GoTo(data, w, target, (b - w.me).angle(), kVmax, false);
}

}  // namespace musashi_behavior
