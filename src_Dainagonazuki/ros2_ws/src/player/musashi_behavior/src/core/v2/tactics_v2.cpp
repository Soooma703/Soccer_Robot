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
#include <cstdio>
#include <cstdlib>
#include <limits>

#include "../behavior.h"

namespace musashi_behavior
{

namespace
{

constexpr double kRobotR = 0.26;         // robot body radius [m]
const double kVmax = MAX_VELOCITY;     // 2.0 m/s, same as Ver1
double kOppSpeed = 1.2 * MAX_VELOCITY;  // assumed opponent speed for time estimates (V2_OPP_SPEED; 3.6 m/s, pessimistic on purpose: margin for delay/noise)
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
// 3D sim (Isaac) measurements, 2026-12-10: the ball slows at 0.32 m/s^2 rolling free
// (the arena assumed 0.6), and the fingers stop a ball reliably only below ~2 m/s.
double kBallDecel = tun("V2_BALL_DECEL", 0.3);   // rolling deceleration [m/s^2]
double kArriveMax = tun("V2_ARRIVE_MAX", 3.0);   // fastest pass a mate can stop [m/s]
// measured: a kick leaves at ~1.4 m/s per power step (1.2 at power 1, 7.1 at 5), not 2.0
double kKickSpeed = tun("V2_KICK_SPEED", 1.4);
double kTurnCost = tun("V2_TURN_COST", 1.0);     // 1 = count the turn before the kick
double kFaceCone = tun("V2_FACE_CONE", 0.4);     // supporters prefer the holder's kicking cone
double kTackle = tun("V2_TACKLE", 1.0);          // 1 = take a held ball head-on at its mouth
double kQuickRestart = tun("V2_QUICK_RESTART", 1.0);  // 1 = play our restarts at once
double kReceive = tun("V2_RECEIVE", 1.0);        // 1 = meet a pass on its line, facing it
double kTm = tun("V2_TM", 1.0);                  // 1 = time-margin tactics (seconds to spare)
double kTmLat = tun("V2_TM_LAT", 0.17);          // our latency, counted in their favour [s]
double kTmPosErr = tun("V2_TM_POSERR", 0.1);     // position error, in their favour [m]
double kTmSafe = tun("V2_TM_SAFE", 1.2);         // carrier keeps the ball with this much time [s]
double kTmPass = tun("V2_TM_PASS", 0.15);        // a pass needs this much to spare [s]
double kKickSettle = tun("V2_KICK_SETTLE", 0.0); // hold the ball this long before kicking [s]
double kKickGate = tun("V2_KICK_GATE", 1.0);     // 1 = never fire into the kicker's recharge time
double kRelease = tun("V2_RELEASE", 1.5);        // pass when an opponent will reach me within [s]
double kPredict = tun("V2_PREDICT", 1.0);        // 1 = opponents' motion in the pass lane check
double kHandicap = tun("V2_HANDICAP", 0.0);     // 0..1 playing-with-people mode, set by the operator
double kAdapt = tun("V2_ADAPT", 0.0);           // 1 = ease off by itself when ahead on goals
double g_soft = 0.0;                            // handicap in effect this cycle
double kKeepDecay = tun("V2_KEEP_DECAY", 0.85);  // holding on is worth less than moving the ball
// 3D arena (MuJoCo), 2026-12-11
double kGkPass = tun("V2_GK_PASS", 1.0);         // 1 = the goalie passes to an open mate instead of clearing
double kSpaceDribble = tun("V2_SPACE_DRIBBLE", 0.0);
double kDribbleProg = tun("V2_DRIBBLE_PROG", 0.8);
double kGkSlow = tun("V2_GK_SLOW", 1.0);
double kCmdRamp = tun("V2_CMD_RAMP", 1.0);
double kHoldOff = tun("V2_HOLD_OFF", 1.0);
double kApproachTm = tun("V2_APPROACH_TM", 0.0);  // >0: go straight for the ball when they are within this many seconds of it
double kSetplayAvg = tun("V2_SETPLAY_AVG", 1.0);  // 1 = average the restart ball, move threshold 0.8 m
double kPassEdge = tun("V2_PASS_EDGE", -0.5);     // pass spots kept this far inside the lines (-0.5 = up to 0.5 m outside)
double kSpaceKick = tun("V2_SPACE_KICK", 0.0);    // 1 = when forced to let go, roll it into space a mate gets first
double kSpaceKickMin = tun("V2_SPACE_KICK_MIN", -0.2);  // least seconds to spare for that space kick
double kSupportBack = tun("V2_SUPPORT_BACK", 1.0);
double kDribbleEdge = tun("V2_DRIBBLE_EDGE", 0.5);  // space dribble keeps 1 m ahead this far inside the lines [m]
double kShieldMate = tun("V2_SHIELD_MATE", 0.0);
double kBallFit = tun("V2_BALL_FIT", 0.0);
double kDoublePress = tun("V2_DOUBLE_PRESS", 0.0);
double kReceiveV = tun("V2_RECEIVE_V", 1.0);
double kFront = tun("V2_FRONT", 0.0);
double kMeet = tun("V2_MEET", 0.0);
double kOppSpeedPass = tun("V2_OPP_SPEED_PASS", 0.0);  // >0: opponent speed used only for pass safety [m/s]
double kOppAcc = tun("V2_OPP_ACC", 0.0);   // >0: opponents accelerate at this rate [m/s^2] from their measured speed
double kOppVmax = tun("V2_OPP_VMAX", 3.0);  // ... up to this speed [m/s]
double kCommit = tun("V2_COMMIT", 0.0);  // >0: drive onto a close ball at this speed, without steering [m/s]    // >0: meet a pass when it is this close along its line [m]
double kMeetV = tun("V2_MEET_V", 1.0);  // ... at up to this speed [m/s]
double kFrontRecv = tun("V2_FRONT_RECV", 0.0);  // 1 = a receiver fears only opponents that can get in front of it
double kFrontShield = tun("V2_FRONT_SHIELD", 0.7);  // with V2_FRONT 2: turn the mouth away below this front threat [s]  // 1 = the holder fears only opponents that can get in front of its mouth  // meet balls faster than this on their line [m/s]
double kReceiveD = tun("V2_RECEIVE_D", 1.5);  // ... when the line passes within this distance [m]  // >0: the Supporter presses their holder too, within this distance of our goal [m]
double kAimRelax = tun("V2_AIM_RELAX", 3.0);   // after 1.5 s of turning, accept this many times the aim tolerance
double kKickOmega = tun("V2_KICK_OMEGA", 0.0);  // >0: kick only while turning slower than this [rad/s]  // 1 = ball velocity from a line fit over 0.4 s of own sightings  // >0: while shielding, face a free mate within this angle [rad] of "away"  // supporters may stand this far behind the ball [m]
double kSupportD = tun("V2_SUPPORT_D", 4.0);   // preferred supporter distance from the ball [m]
double kSupportW = tun("V2_SUPPORT_W", 0.1);   // how strongly that distance is kept  // 1 = keep the MSL distance at the opponents' restarts until the ball moves  // 1 = accelerate from the last command, not the lagging measured speed   // 1 = the goalie also blocks slow balls rolling to the line  // weight of progress to goal in the space dribble  // 1 = dribble into time to spare, ball turned away from the nearest opponent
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
  kBallDecel = tun("V2_BALL_DECEL", 0.3);
  kArriveMax = tun("V2_ARRIVE_MAX", 3.0);
  kKickSpeed = tun("V2_KICK_SPEED", 1.4);
  kTurnCost = tun("V2_TURN_COST", 1.0);
  kFaceCone = tun("V2_FACE_CONE", 0.4);
  kTackle = tun("V2_TACKLE", 1.0);
  kQuickRestart = tun("V2_QUICK_RESTART", 1.0);
  kReceive = tun("V2_RECEIVE", 1.0);
  kTm = tun("V2_TM", 1.0);
  kTmLat = tun("V2_TM_LAT", 0.17);
  kTmPosErr = tun("V2_TM_POSERR", 0.1);
  kTmSafe = tun("V2_TM_SAFE", 1.2);
  kTmPass = tun("V2_TM_PASS", 0.15);
  kKickSettle = tun("V2_KICK_SETTLE", 0.0);
  kKickGate = tun("V2_KICK_GATE", 1.0);
  kRelease = tun("V2_RELEASE", 1.5);
  kPredict = tun("V2_PREDICT", 1.0);
  kHandicap = tun("V2_HANDICAP", 0.0);
  kAdapt = tun("V2_ADAPT", 0.0);
  kKeepDecay = tun("V2_KEEP_DECAY", 0.85);
  kGkPass = tun("V2_GK_PASS", 1.0);
  kSpaceDribble = tun("V2_SPACE_DRIBBLE", 0.0);
  kDribbleProg = tun("V2_DRIBBLE_PROG", 0.8);
  kGkSlow = tun("V2_GK_SLOW", 1.0);
  kCmdRamp = tun("V2_CMD_RAMP", 1.0);
  kHoldOff = tun("V2_HOLD_OFF", 1.0);
  kApproachTm = tun("V2_APPROACH_TM", 0.0);
  kSetplayAvg = tun("V2_SETPLAY_AVG", 1.0);
  kPassEdge = tun("V2_PASS_EDGE", -0.5);
  kSpaceKick = tun("V2_SPACE_KICK", 0.0);
  kSpaceKickMin = tun("V2_SPACE_KICK_MIN", -0.2);
  kSupportBack = tun("V2_SUPPORT_BACK", 1.0);
  kShieldMate = tun("V2_SHIELD_MATE", 0.0);
  kBallFit = tun("V2_BALL_FIT", 0.0);
  kDoublePress = tun("V2_DOUBLE_PRESS", 0.0);
  kReceiveV = tun("V2_RECEIVE_V", 1.0);
  kFront = tun("V2_FRONT", 0.0);
  kMeet = tun("V2_MEET", 0.0);
  kOppSpeed = tun("V2_OPP_SPEED", 1.2 * MAX_VELOCITY);
  kOppSpeedPass = tun("V2_OPP_SPEED_PASS", 0.0);
  kOppAcc = tun("V2_OPP_ACC", 0.0);
  kOppVmax = tun("V2_OPP_VMAX", 3.0);
  kCommit = tun("V2_COMMIT", 0.0);
  kMeetV = tun("V2_MEET_V", 1.0);
  kFrontRecv = tun("V2_FRONT_RECV", 0.0);
  kFrontShield = tun("V2_FRONT_SHIELD", 0.7);
  kReceiveD = tun("V2_RECEIVE_D", 1.5);
  kAimRelax = tun("V2_AIM_RELAX", 3.0);
  kKickOmega = tun("V2_KICK_OMEGA", 0.0);
  kDribbleEdge = tun("V2_DRIBBLE_EDGE", 0.5);
  kSupportD = tun("V2_SUPPORT_D", 4.0);
  kSupportW = tun("V2_SUPPORT_W", 0.1);
}

bool v2_cmd_ramp() {return kCmdRamp > 0.5;}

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

// Time for an opponent to cover d metres, starting at speed v0 along the way.
// V2_OPP_ACC 0: the old pessimistic model (already at 2.7 m/s). With an
// acceleration (the robots reach about 3 m/s^2): measured Ver1 speeds are a median
// 0.6 m/s and 1.7 m/s at the 95th percentile, so most are far from top speed.
double opp_reach(double d, double v0, double spd = -1.0)
{
  if (kOppAcc <= 0.0) {return d / (spd > 0.0 ? spd : kOppSpeed);}
  v0 = clampd(v0, 0.0, kOppVmax);
  const double t1 = (kOppVmax - v0) / kOppAcc;
  const double d1 = v0 * t1 + 0.5 * kOppAcc * t1 * t1;
  if (d <= d1) {return (-v0 + std::sqrt(v0 * v0 + 2.0 * kOppAcc * d)) / kOppAcc;}
  return t1 + (d - d1) / kOppVmax;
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
  for (size_t k = 0; k < w.opps.size(); ++k) {
    const V2Vec & o = w.opps[k];
    double t = 0.0;
    const double d = seg_dist(o, from, to, &t);
    // a body already on the line near the kicker: the ball hits it at once
    if (d < kRobotR + 0.11 + 0.03 && t * len < 1.5) {return -5.0;}
    const double along = len * t;
    const double disc = std::max(0.0, v0 * v0 - 2.0 * kBallDecel * along);
    const double tb = (v0 - std::sqrt(disc)) / kBallDecel;
    double reach = std::max(0.0, d - kRobotR - 0.11 - drift * t);
    if (kPredict > 0.5 && k < w.opp_vel.size()) {
      // where it will be when the ball passes, if it keeps going (for half the time)
      const V2Vec ahead = o + w.opp_vel[k] * (0.5 * tb);
      double t2 = 0.0;
      reach = std::min(reach, std::max(0.0, seg_dist(ahead, from, to, &t2) - kRobotR - 0.11 - drift * t2));
    }
    // pessimistic on purpose: we do not see how opponents move, so assume they
    // are already running at full speed and react at once
    const double v_to = k < w.opp_vel.size() ? v2dot(w.opp_vel[k], (V2Vec(from + (to - from) * t) - o).unit()) : 0.0;
    const double to_ = opp_reach(reach, v_to, kOppSpeedPass) + 0.2;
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
    const double v0 = kKickSpeed * pw;
    const double v_end2 = v0 * v0 - 2.0 * kBallDecel * len;
    if (v_end2 < 0.25) {continue;}                // stops short
    if (std::sqrt(v_end2) > kArriveMax) {continue;}   // too hard to stop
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
  return static_cast<int>(clampd(std::round(v0 / kKickSpeed), 1.0, 5.0));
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

// ---------------------------------------------------------------- time margin
// "Seconds to spare" (V2_TM): every decision compares when we can be somewhere with
// when they can. Opponents are moved ahead by their velocity over our latency, and
// latency and position error count in their favour, so more delay simply makes the
// whole team more careful.
double opp_time(const V2World & w, const V2Vec & p)
{
  double t = 9.0;
  for (size_t k = 0; k < w.opps.size(); ++k) {
    const V2Vec v = k < w.opp_vel.size() ? w.opp_vel[k] : V2Vec();
    const V2Vec o = w.opps[k] + v * kTmLat;
    const double d = std::max(0.0, v2dist(o, p) - kRobotR - 0.11 - kTmPosErr);
    // already heading there: no time to react or turn
    const double react = v2dot(v, (p - o).unit()) > 0.5 ? 0.0 : 0.15;
    t = std::min(t, opp_reach(d, v2dot(v, (p - o).unit())) + react - kTmLat);
  }
  return std::max(0.0, t);
}

// our quickest player, leaving out the one at `skip` (the ball carrier)
double mate_time(const V2World & w, const V2Vec & p, const V2Vec & skip)
{
  double t = 9.0;
  for (const auto & q : w.field) {
    if (v2dist(q.p, skip) < 0.3) {continue;}
    const double turn = std::fabs(angdiff((p - q.p).angle(), q.heading));
    t = std::min(t, v2dist(q.p, p) / kVmax + 0.1 + 0.15 * turn);
  }
  return t;
}

double roll_time(double v0, double len)
{
  const double disc = v0 * v0 - 2.0 * kBallDecel * len;
  if (disc <= 0.0) {return 99.0;}
  return (v0 - std::sqrt(disc)) / kBallDecel;
}

struct TmPass
{
  bool ok{false};
  V2Vec pt;
  int power{1};
  double margin{-9.0};
  double value{-9.0};
};

// The pass with the most seconds to spare: the lane (opponents vs ball, during the
// turn and the roll) and the reception (opponents vs ball and receiver at the spot).
double front_threat_at(const V2World & w, const V2Vec & me, double heading);

TmPass tm_best_pass(const V2World & w, double heading)
{
  TmPass best;
  const V2Vec goal = opp_goal(w);
  for (const auto & m : w.field) {
    if (m.me) {continue;}
    const V2Vec fwd = (goal - m.p).unit();
    const V2Vec cand[6] = {m.p, m.p + fwd * 0.8, m.p + fwd * 1.6,
      m.p + v2polar(0.8, fwd.angle() + 0.9), m.p + v2polar(0.8, fwd.angle() - 0.9), m.p - fwd * 0.6};
    for (const auto & c : cand) {
      const V2Vec pt = in_field(w, c, kPassEdge);
      const double len = v2dist(w.me, pt);
      if (len < 1.2 || len > 10.0) {continue;}
      const double turn = std::fabs(angdiff((pt - w.me).angle(), heading));
      const double turn_t = turn / 2.25 + 0.1;
      for (int pw = 1; pw <= 5; ++pw) {
        const double v0 = kKickSpeed * pw;
        const double v_end2 = v0 * v0 - 2.0 * kBallDecel * len;
        if (v_end2 < 0.25 || std::sqrt(v_end2) > kArriveMax) {continue;}
        const double tb = turn_t + roll_time(v0, len);
        const double lane = pass_margin(w, w.me, pt, v0) - turn_t;
        // the receiver faces the ball: only opponents that can get in front of it count
        const double t_opp = kFrontRecv > 0.5 ? front_threat_at(w, pt, (w.me - pt).angle()) : opp_time(w, pt);
        const double recv = t_opp - std::max(tb, mate_time(w, pt, w.me));
        const double margin = std::min(lane, recv);
        const double value = 0.5 * clampd(margin, -1.0, 1.5) + 0.03 * (pt.x - w.me.x) +
          0.6 * eval_shot(w, pt).prob - 0.05 * turn_t;
        if (margin > kTmPass && value > best.value) {
          best.ok = true; best.pt = pt; best.power = pw; best.margin = margin; best.value = value;
        }
      }
    }
  }
  return best;
}

// Must let go and no mate is free: instead of a full-power clearance (it mostly
// went out or to them), roll the ball softly into the space a mate reaches before
// any opponent. Margin = their time to the spot - max(ball time, our quickest mate).
TmPass tm_space_kick(const V2World & w, double heading)
{
  TmPass best;
  for (int a = 0; a < 16; ++a) {
    const double ang = a * kPi / 8.0;
    for (double len : {2.5, 3.5, 5.0, 6.5}) {
      const V2Vec pt = w.me + v2polar(len, ang);
      if (std::fabs(pt.x) > w.L / 2.0 - 0.8 || std::fabs(pt.y) > w.W / 2.0 - 0.8) {continue;}
      if (in_own_penalty(w, pt, 0.5)) {continue;}
      const double turn = std::fabs(angdiff(ang, heading));
      const double turn_t = turn / 2.25 + 0.1;
      for (int pw = 1; pw <= 3; ++pw) {
        const double v0 = kKickSpeed * pw;
        const double v_end2 = v0 * v0 - 2.0 * kBallDecel * len;
        if (v_end2 < 0.25 || std::sqrt(v_end2) > kArriveMax) {continue;}
        const double tb = turn_t + roll_time(v0, len);
        const double lane = pass_margin(w, w.me, pt, v0) - turn_t;
        const double recv = opp_time(w, pt) - std::max(tb, mate_time(w, pt, w.me));
        const double margin = std::min(lane, recv);
        const double value = clampd(margin, -1.0, 1.5) + 0.04 * (pt.x - w.me.x) - 0.05 * turn_t;
        if (value > best.value) {
          best.ok = margin > kSpaceKickMin; best.pt = pt; best.power = pw; best.margin = margin; best.value = value;
        }
      }
    }
  }
  return best;
}

// Contact table (3D arena, 25k holding samples): the holder loses the ball almost
// only to an opponent in FRONT of its mouth (within 45 deg of its heading): about
// 12 % a second, against about 1 % for one at its side or back. So what counts is
// when an opponent can stand in front of the ball, going round our body if needed.
double front_threat_at(const V2World & w, const V2Vec & me, double heading)
{
  const V2Vec u = v2polar(1.0, heading);
  const V2Vec front = me + u * (0.285 + 0.40);      // where a tackler stands
  double t = 9.0;
  for (size_t k = 0; k < w.opps.size(); ++k) {
    const V2Vec v = k < w.opp_vel.size() ? w.opp_vel[k] : V2Vec();
    const V2Vec o = w.opps[k] + v * kTmLat;
    const V2Vec rel = o - me;
    double path;
    if (v2dot(rel, u) > 0.3 * rel.norm()) {
      path = v2dist(o, front);                          // already on the front side
    } else {
      // round our body: via the shoulder on its side
      const double side = (u.x * rel.y - u.y * rel.x) > 0 ? 1.0 : -1.0;
      const V2Vec shoulder = me + u.perp() * (side * 0.65) + u * 0.3;
      path = v2dist(o, shoulder) + v2dist(shoulder, front);
    }
    const double react = v2dot(v, (front - o).unit()) > 0.5 ? 0.0 : 0.15;
    t = std::min(t, opp_reach(std::max(0.0, path - 0.15), v2dot(v, (front - o).unit())) + react - kTmLat);
  }
  return std::max(0.0, t);
}

double front_threat(const V2World & w, double heading) {return front_threat_at(w, w.me, heading);}

// Where an opponent's pass has the most time to spare: stand on that lane, near the
// receiver, so the holder has fewer options and less time.
std::vector<V2Vec> tm_block_points(const V2World & w)
{
  std::vector<V2Vec> out;
  if (w.opps.empty()) {return out;}
  size_t h = 0;
  for (size_t i = 1; i < w.opps.size(); ++i) {
    if (v2dist(w.opps[i], w.ball) < v2dist(w.opps[h], w.ball)) {h = i;}
  }
  std::vector<std::pair<double, V2Vec>> lanes;
  for (size_t i = 0; i < w.opps.size(); ++i) {
    if (i == h) {continue;}
    const V2Vec r = w.opps[i];
    const double len = v2dist(w.ball, r);
    if (len < 1.0 || len > 10.0) {continue;}
    // our quickest time to the middle of the lane, minus the ball's time there
    const V2Vec mid = w.ball + (r - w.ball) * 0.6;
    double ours = 9.0;
    for (const auto & q : w.field) {ours = std::min(ours, v2dist(q.p, mid) / kVmax + 0.1);}
    const double spare = ours - (0.6 * len) / 4.0;
    // their lanes towards our goal matter more
    const double danger = 0.15 * (w.ball.x - r.x);
    lanes.push_back({spare + danger, r + (w.ball - r).unit() * std::min(1.2, 0.4 * len)});
  }
  std::sort(lanes.begin(), lanes.end(),
    [](const std::pair<double, V2Vec> & a, const std::pair<double, V2Vec> & b) {return a.first > b.first;});
  for (const auto & l : lanes) {out.push_back(l.second);}
  return out;
}

V2Vec support_spot(const V2World & w, const V2Memory & m, const V2Vec & avoid_from,
  const V2Vec * avoid2 = nullptr)
{
  double best = -1e9;
  V2Vec best_p(w.ball.x - 2.0, 0.0);
  // where the ball holder faces: in 3D it cannot turn with an opponent on it, so
  // a supporter is only useful inside the cone it can kick into without turning
  V2Vec face = (V2Vec(w.L / 2.0, 0.0) - w.ball).unit();
  for (const auto & q : w.field) {if (q.haveBall) {face = v2polar(1.0, q.heading);}}
  for (double dx = -kSupportBack; dx <= 6.01; dx += 0.5) {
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
        if (kTm > 0.5) {
          // seconds to spare for a ball played here now: the lane and the reception
          const double tb = roll_time(std::min(kKickSpeed * 5.0, std::sqrt(4.0 + 2.0 * kBallDecel * d)), d) + 0.3;
          const double recv = clampd(opp_time(w, p) - tb, -1.0, 1.5);
          s = 1.0 * shot + 0.6 * lane + 0.6 * recv - kSupportW * std::fabs(d - kSupportD) + 0.04 * dx;
        }
        if (kFaceCone > 0.0) {s += kFaceCone * clampd((v2dot((p - w.ball).unit(), face) - 0.75) / 0.25, -1.0, 1.0);}
      }
      if (m.support_valid && v2dist(p, m.support) < 0.8) {s += kSupport > 0.5 ? 0.02 : 0.25;}   // hysteresis
      if (s > best) {best = s; best_p = p;}
    }
  }
  return best_p;
}

// A clearance that does not hit the robot pressing on us: the open direction
// closest to `want` within 80 deg of where we face (turning is slow under pressure).
double free_dir(const V2World & w, double want)
{
  double best_s = -1e9, best = want;
  for (int k = -8; k <= 8; ++k) {
    const double a = w.heading + k * 10.0 * kPi / 180.0;
    const V2Vec end = w.me + v2polar(2.5, a);
    double clear = 2.5;
    for (const auto & o : w.opps) {clear = std::min(clear, seg_dist(o, w.me, end));}
    if (std::fabs(end.y) > w.W / 2.0 + 0.5) {clear -= 1.0;}
    const double s = clear - 0.3 * std::fabs(angdiff(a, want)) - 0.2 * std::fabs(angdiff(a, w.heading));
    if (s > best_s) {best_s = s; best = a;}
  }
  return best;
}

// playing with people: shots get softer and less exact, so a human keeper has a chance
int shot_power()
{
  return std::max(1, static_cast<int>(std::lround(KICKER_MAX_POWER * (1.0 - 0.35 * g_soft))));
}

double soft_aim(double aim)
{
  if (g_soft <= 0.0) {return aim;}
  const double u = (std::rand() / static_cast<double>(RAND_MAX)) * 2.0 - 1.0;
  return aim + u * g_soft * 6.0 * kPi / 180.0;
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
  const double omega_cap = w.have_ball ? 3.75 : MAX_OMEGA;   // with the ball: 1.5x of 2.5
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
    v2.setplay_moved_n = 0;
    v2.setplay_samples = seen ? 1 : 0;
    return;
  }
  if (!v2.setplay_ball_valid && seen) {
    v2.setplay_ball_valid = true;
    v2.setplay_ball = b;
    v2.setplay_samples = 1;
  }
  // a far ball is seen with half a metre of noise: compare with the average of the
  // sightings so far, not with one of them
  const double moved_d = kSetplayAvg > 0.5 ? 0.8 : 0.5;
  const bool moved_now = v2.setplay_ball_valid && seen && v2dist(b, v2.setplay_ball) > moved_d;
  if (kSetplayAvg > 0.5 && seen && !moved_now && v2.setplay_samples > 0) {
    const int n = std::min(v2.setplay_samples, 30);
    v2.setplay_ball = (v2.setplay_ball * n + b) * (1.0 / (n + 1));
    ++v2.setplay_samples;
  }
  if (seen) {v2.setplay_moved_n = moved_now ? v2.setplay_moved_n + 1 : 0;}
  // with V2_HOLD_OFF, one noisy sighting must not end the opponents' restart
  const bool moved = moved_now && (kHoldOff < 0.5 || v2.setplay_moved_n >= 3);
  // our own restart: play it at once with the normal tactics (the legacy routine
  // spent seconds lining up, and the opponents were on the ball before our kick)
  const bool ours = kQuickRestart > 0.5 && (data.action == Action::Run::MyKickOff ||
    data.action == Action::Run::MyFreeKick || data.action == Action::Run::MyThrowIn ||
    data.action == Action::Run::MyGoalKick || data.action == Action::Run::MyCornerKick);
  if (ours || moved || now - v2.setplay_start > 10000.0) {
    data.action = Action::InPlay;
    data.state = State::Init;
    v2.setplay_action = -1;
  }
}

// MSL: at the opponents' kick-off we stay out of the centre circle (and in our half),
// at their other restarts 3 m from the ball, until the ball is in play. The legacy
// restart code walked up to the ball and touched it first, a foul in a real match.
bool Behavior::v2HoldOff(Data & data)
{
  if (kHoldOff < 0.5 || data.role == Role::Goalie) {return false;}
  const int a = data.action;
  const bool opp_run = a == Action::Run::OppKickOff || a == Action::Run::OppFreeKick ||
    a == Action::Run::OppThrowIn || a == Action::Run::OppGoalKick || a == Action::Run::OppCornerKick;
  if (!opp_run) {return false;}
  // the ball where the restart started (we may not see it this cycle)
  if (!v2.setplay_ball_valid && data.ball.distance < 0.0) {return false;}
  const V2Vec me(data.position.x, data.position.y);
  const V2Vec b = v2.setplay_ball_valid ? v2.setplay_ball : V2Vec(data.ball.position.x, data.ball.position.y);
  const bool kickoff = a == Action::Run::OppKickOff;
  const double keep = kickoff ? 2.3 : 3.2;
  V2Vec target = me;
  const double d = v2dist(me, b);
  if (d < keep) {target = b + (d > 0.05 ? (me - b).unit() : V2Vec(-1.0, 0.0)) * keep;}
  if (kickoff && target.x > -0.4) {target.x = -0.4;}
  const V2Vec e = target - me;
  const double dist = e.norm();
  const double speed = dist < 0.02 ? 0.0 : std::min({kVmax, 3.0 * dist, std::sqrt(5.0 * dist)});
  // world -> body frame
  const double h = data.position.angle;
  const V2Vec v = e.unit() * speed;
  const V2Vec vb(std::cos(-h) * v.x - std::sin(-h) * v.y, std::sin(-h) * v.x + std::cos(-h) * v.y);
  const double face = (b - me).angle();
  move(vb.norm(), vb.angle(), clampd(4.0 * angdiff(face, h), -MAX_OMEGA, MAX_OMEGA));
  data.moveto_position.x = target.x;
  data.moveto_position.y = target.y;
  return true;
}

// ================================================================= main
void Behavior::v2Run(Data & data)
{
  // kAdapt 1: ease off once two goals ahead. kAdapt 2: aim for a close game, easing off
  // when ahead and playing harder again when behind (0.25 per goal of difference).
  if (kAdapt > 1.5) {
    g_soft = clampd(kHandicap + 0.25 * v2.goal_diff, 0.0, 1.0);
  } else {
    g_soft = clampd(kHandicap + (kAdapt > 0.5 ? 0.3 * std::max(0, v2.goal_diff - 1) : 0.0), 0.0, 1.0);
  }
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
    if (kBallFit > 0.5) {
      // A noisy far ball gives a velocity that swings by +-15 deg every frame, and
      // the intercept point jumps around. Fit a straight line through the last
      // sightings instead (0.4 s), and start again when the ball leaves the line
      // (kicked, bounced, stopped by a robot).
      auto & n = v2.bh_n;
      if (n > 0) {
        // where the fit says the ball is now
        double st = 0, sx = 0, sy = 0, stt = 0, stx = 0, sty = 0;
        for (int k = 0; k < n; ++k) {
          const double t = (v2.bh_t[k] - w.now) / 1000.0;
          st += t; sx += v2.bh_x[k]; sy += v2.bh_y[k]; stt += t * t; stx += t * v2.bh_x[k]; sty += t * v2.bh_y[k];
        }
        const double den = n * stt - st * st;
        double vx = 0, vy = 0;
        if (n >= 3 && den > 1e-9) {vx = (n * stx - st * sx) / den; vy = (n * sty - st * sy) / den;}
        const double px = (sx - vx * st) / n, py = (sy - vy * st) / n;
        const double dist_me = v2dist(w.ball, w.me);
        const double tol = 0.5 + 0.12 * dist_me;   // what the noise can explain
        if (std::hypot(w.ball.x - px, w.ball.y - py) > tol || w.now - v2.bh_t[n - 1] > 300.0) {n = 0;}
      }
      // drop samples older than 0.4 s, keep at most 12
      int keep = 0;
      for (int k = 0; k < n; ++k) {
        if (w.now - v2.bh_t[k] <= 400.0) {
          v2.bh_t[keep] = v2.bh_t[k]; v2.bh_x[keep] = v2.bh_x[k]; v2.bh_y[keep] = v2.bh_y[k]; ++keep;
        }
      }
      n = keep;
      if (n == 12) {
        for (int k = 1; k < 12; ++k) {v2.bh_t[k - 1] = v2.bh_t[k]; v2.bh_x[k - 1] = v2.bh_x[k]; v2.bh_y[k - 1] = v2.bh_y[k];}
        n = 11;
      }
      v2.bh_t[n] = w.now; v2.bh_x[n] = w.ball.x; v2.bh_y[n] = w.ball.y; ++n;
      if (n >= 4 && data.haveBall == 0) {
        double st = 0, sx = 0, sy = 0, stt = 0, stx = 0, sty = 0;
        for (int k = 0; k < n; ++k) {
          const double t = (v2.bh_t[k] - w.now) / 1000.0;
          st += t; sx += v2.bh_x[k]; sy += v2.bh_y[k]; stt += t * t; stx += t * v2.bh_x[k]; sty += t * v2.bh_y[k];
        }
        const double den = n * stt - st * st;
        if (den > 1e-9) {
          const double vx = (n * stx - st * sx) / den, vy = (n * sty - st * sy) / den;
          w.ball_vel = V2Vec(vx, vy);
          w.ball = V2Vec((sx - vx * st) / n, (sy - vy * st) / n);
        }
      }
    }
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
    if (t.role == Role::Goalie) {
      w.gk_hold = t.haveBall != 0;
      w.gk = V2Vec(t.position.x, t.position.y);
      continue;
    }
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
  // opponent velocities: match each to the nearest one last cycle, smooth
  {
    const double dt = (w.now - v2.prev_opps_t) / 1000.0;
    for (const auto & o : w.opps) {
      V2Vec v;
      if (dt > 0.01 && dt < 0.3) {
        double best = 0.5;
        for (size_t j = 0; j < v2.prev_opps.size(); ++j) {
          const double d = v2dist(o, v2.prev_opps[j]);
          if (d < best) {
            best = d;
            const V2Vec raw = (o - v2.prev_opps[j]) * (1.0 / dt);
            const V2Vec pv = j < v2.prev_opp_vel.size() ? v2.prev_opp_vel[j] : V2Vec();
            v = pv * 0.6 + raw * 0.4;
          }
        }
      }
      if (v.norm() > 3.0) {v = v.unit() * 3.0;}
      w.opp_vel.push_back(v);
    }
    v2.prev_opps = w.opps;
    v2.prev_opp_vel = w.opp_vel;
    v2.prev_opps_t = w.now;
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
  const bool gk_outlet = kGkPass > 0.5 && w.gk_hold;   // our goalie has it and looks for a pass
  we_hold = we_hold || gk_outlet;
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
  const auto blocks = (kTm > 0.5 && phase != Ours) ? tm_block_points(w) : std::vector<V2Vec>();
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
            if ((kTriangle > 0.5 || kTm > 0.5) && w.ball.x > -2.0) {
              // Proposal 5: a second pass option at another angle, so the ball
              // carrier always has two (a triangle)
              const V2Vec first = support_spot(w, v2, attacker_pos);
              return support_spot(w, v2, attacker_pos, &first);
            }
            return out_of_own_penalty(w, V2Vec(std::min(w.ball.x - 7.0, -3.0), -0.25 * w.ball.y), 0.8);
          } else {
            if (blocks.size() >= 2) {return out_of_own_penalty(w, blocks[1]);}
            const size_t k = (phase == Theirs && dl.size() >= 2) ? 1 : 0;
            if (dl.size() > k) {return out_of_own_penalty(w, mark_point(w, dl[k].p));}
            return out_of_own_penalty(w, V2Vec(-w.L / 2.0 + w.pa_d + 1.5, w.ball.y > 0 ? -1.5 : 1.5));
          }
        default:  // Supporter
          if (phase == Ours) {return support_spot(w, v2, attacker_pos);}
          if (kDoublePress > 0.0 && phase == Theirs && v2dist(w.ball, own_goal(w)) < kDoublePress) {
            // second presser: Ver1 wins balls by putting two robots on the holder.
            // Stand beside the ball on the goal side, away from our first presser,
            // so the holder can neither turn nor dribble towards our goal.
            const V2Vec g = (own_goal(w) - w.ball).unit();
            const V2Vec a = w.ball + (g * 0.5 + g.perp() * 0.87) * 0.95;
            const V2Vec b = w.ball + (g * 0.5 - g.perp() * 0.87) * 0.95;
            return out_of_own_penalty(w, v2dist(a, attacker_pos) > v2dist(b, attacker_pos) ? a : b);
          }
          if (!blocks.empty()) {return out_of_own_penalty(w, blocks[0]);}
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
  if (my_index == att && gk_outlet) {
    // our goalie holds the ball: do not crowd it, offer a pass on the other side
    data.role = v2.role = V2Role::Supporter;
    const V2Vec first = support_spot(w, v2, w.gk);
    V2Vec p(first.x, std::fabs(first.y) > 1.0 ? -first.y : first.y + (first.y > 0 ? -3.0 : 3.0));
    p = out_of_own_penalty(w, in_field(w, p, 0.8), 0.8);
    v2GoTo(data, w, p, (w.ball - p).angle(), kVmax, true);
    return;
  }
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
    bool contested = nearest_opp(w, bp) < 0.7;
    if (kApproachTm > 0.0) {
      // no time to walk round the ball: if they can reach it within kApproachTm s
      // of us, take it from whatever side we are on (the space dribble turns us later)
      const double mine = d / kVmax + 0.1;
      if (opp_time(w, bp) - mine < kApproachTm) {contested = true;}
    }
    if (kReceive > 0.5 && w.ball_vel.norm() > kReceiveV && v2dot(w.ball_vel, w.me - w.ball) > 0.0) {
      // the ball is coming at me (a pass): step onto its line and face it, so it
      // rolls straight into the mouth; chasing it sideways makes it bounce off
      const V2Vec vh = w.ball_vel.unit();
      const double along = v2dot(w.me - w.ball, vh);
      const V2Vec c = w.ball + vh * std::max(0.3, along);
      if (v2dist(c, w.me) < kReceiveD) {
        if (kMeet > 0.0 && along < kMeet && v2dist(c, w.me) < 0.3) {
          // on the line and the ball is close: go and meet it. Contact table: a
          // robot standing still keeps only ~40 % of the balls that reach its mouth,
          // one driving onto the ball ~90 %.
          v2GoTo(data, w, w.ball + vh * 0.285, (vh * -1.0).angle(), kMeetV, false);
          return;
        }
        v2GoTo(data, w, c + vh * 0.285, (vh * -1.0).angle(), kVmax, false);
        return;
      }
    }
    if (kTackle > 0.5 && w.ball_vel.norm() < 1.5) {
      // an opponent has the ball in its mouth: only the front of its mouth is open,
      // so go there and meet the ball head-on (from the side its body is in the way)
      int holder = -1;
      double hd = 0.45;
      for (size_t k = 0; k < w.opps.size(); ++k) {
        const double dk = v2dist(w.opps[k], w.ball);
        if (dk < hd) {hd = dk; holder = static_cast<int>(k);}
      }
      if (holder >= 0) {
        const V2Vec o = w.opps[holder];
        const V2Vec ov = holder < static_cast<int>(w.opp_vel.size()) ? w.opp_vel[holder] : V2Vec();
        const V2Vec u = (w.ball - o).unit();                  // its mouth direction
        const V2Vec ball_ahead = w.ball + ov * 0.3;
        const V2Vec front = ball_ahead + u * 0.30;            // my centre, facing the ball
        const V2Vec rel_me = w.me - w.ball;
        if (v2dot(rel_me.unit(), u) < 0.5 && rel_me.norm() > 0.4) {
          // not in front yet: come round the side away from its body
          const double side = (u.x * rel_me.y - u.y * rel_me.x) > 0 ? 1.0 : -1.0;
          const V2Vec way = ball_ahead + u * 0.75 + u.perp() * (side * 0.55);
          v2GoTo(data, w, way, (w.ball - w.me).angle(), kVmax, true);
        } else {
          v2GoTo(data, w, front, (w.ball - w.me).angle(), kVmax, false);
        }
        return;
      }
    }
    const bool behind = v2dot(rel.unit(), D) > std::cos(55.0 * kPi / 180.0);
    if (contested && g_soft > 0.3 && nearest_opp(w, bp) < 0.45) {
      // playing with people: close the way to our goal and wait, do not barge in
      const V2Vec guard = bp + (own_goal(w) - bp).unit() * (0.6 + 0.6 * g_soft);
      v2GoTo(data, w, guard, rel.angle(), kVmax, true);
      return;
    }
    if (behind || contested || d < 0.45 || w.ball_vel.norm() > 1.5) {
      const double v = d > 1.2 ? kVmax : 0.9 + 0.9 * d;
      const double face_err = std::fabs(angdiff(rel.angle(), w.heading));
      if (kCommit > 0.0 && v2dist(w.me, w.ball) < 0.9 && face_err < 0.5) {
        // last metre, mouth on the ball: drive in at a steady speed, no steering.
        // Contact table: a robot that stops next to the ball keeps it ~40 % of the
        // time, one that drives onto it ~90 %.
        const V2Vec into = (w.ball - w.me).unit() * kCommit;
        const V2Vec vb(std::cos(-w.heading) * into.x - std::sin(-w.heading) * into.y,
          std::sin(-w.heading) * into.x + std::cos(-w.heading) * into.y);
        move(vb.norm(), vb.angle(), clampd(4.0 * angdiff((w.ball - w.me).angle(), w.heading), -MAX_OMEGA, MAX_OMEGA));
        data.moveto_position.x = w.ball.x;
        data.moveto_position.y = w.ball.y;
        return;
      }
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
    // for the logs: the aim, at a distance equal to the kick mode (1 shot, 2 pass, 3 clear)
    data.moveto_position.x = w.me.x + v2.kick_mode * std::cos(v2.aim_heading);
    data.moveto_position.y = w.me.y + v2.kick_mode * std::sin(v2.aim_heading);
    // heading by the time the command acts (we are still turning)
    const double err = angdiff(v2.aim_heading, w.heading + data.odometry.omega * kLatency);
    const double since = (w.now - v2.kick_since) / 1000.0;
    // the sim/robot kicks only a ball sitting in the mouth, and a kicker fired for
    // nothing cannot fire again for KICKER_WAIT_TIME: wait for a settled ball and a
    // charged kicker instead of wasting the kick
    const bool settled = held_s >= kKickSettle;
    const bool charged = kKickGate < 0.5 || w.now - v2.kicked_at > KICKER_WAIT_TIME + 100.0;
    const bool steady = kKickOmega <= 0.0 || std::fabs(data.odometry.omega) < kKickOmega;
    if ((std::fabs(err) < v2.aim_tol || (since > 1.5 && std::fabs(err) < kAimRelax * v2.aim_tol)) && steady &&
      settled && charged)
    {
      v2Kick(data, v2.kick_power);
      stop();
      return;
    }
    if (since > 2.0) {v2.kick_mode = 0;}  // could not turn in time: decide again
    else {
      const double omega = clampd(4.0 * err, -3.75, 3.75);
      move(0.15, 0.0, omega);
      return;
    }
  }

  // decide: shoot, pass or dribble
  const ShotEval shot = eval_shot(w, w.me);
  const double d_goal = v2dist(w.me, goal);
  double press = 99.0;
  for (const auto & o : w.opps) {press = std::min(press, v2dist(o, w.me));}
  // when will an opponent be on me? (its distance over its closing speed, or over
  // its top speed if it is already close)
  double threat = 99.0;
  for (size_t k = 0; k < w.opps.size(); ++k) {
    const V2Vec rel = w.me - w.opps[k];
    const double gap = std::max(0.0, rel.norm() - 2.0 * kRobotR - 0.15);
    const double closing = k < w.opp_vel.size() ? v2dot(w.opp_vel[k], rel.unit()) : 0.0;
    const double tt = gap / std::max(0.3, closing);
    threat = std::min(threat, std::min(tt, gap / kOppSpeed + 0.6));
  }
  if (kFront > 0.5) {threat = front_threat(w, w.heading);}
  const bool under_threat = kRelease > 0.0 && threat < kRelease;
  const TmPass tm_pass = kTm > 0.5 ? tm_best_pass(w, w.heading) : TmPass();

  int pass_to = -1;
  double pass_val = -1e9;
  int dbg_cands = 0;
  double dbg_margin = -9.0;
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
      const V2Vec pt = in_field(w, m.p + fwd * (0.8 * k), kPassEdge);
      int pw = pass_power(v2dist(w.me, pt));
      const double margin = kPassPow > 0.5 ? best_pass(w, w.me, pt, &pw) : pass_margin(w, w.me, pt);
      // the kick waits for the turn: a pass behind me costs time the pressing
      // opponent uses (in 3D a robot glued to the holder makes turning slow)
      const double turn = std::fabs(angdiff((pt - w.me).angle(), w.heading));
      const double turn_t = kTurnCost > 0.5 ? turn / 2.25 + 0.1 : 0.0;
      if (kTurnCost > 0.5 && turn_t > std::max(0.5, threat + 0.3)) {continue;}
      ++dbg_cands;
      dbg_margin = std::max(dbg_margin, margin);
      if (margin < 0.15) {continue;}
      const double open = clampd(nearest_opp(w, pt), 0.0, 3.0);
      const double val = 0.7 * eval_shot(w, pt).prob + 0.12 * (pt.x - w.me.x) / 3.0 +
        0.1 * open / 3.0 + 0.1 * clampd(margin, 0.0, 1.0) + kPassBias + 0.3 * g_soft - 0.1 * turn_t;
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
        const V2Vec pt = in_field(w, m.p + fwd * (0.7 * k), kPassEdge);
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
      commit(1, soft_aim(shot.aim), std::max(0.03, shot.gap / 4.0), shot_power());
    } else if (pv_to >= 0 && v_pass >= v_keep) {
      commit(2, (pv_pt - w.me).angle(), 0.06, pass_power(v2dist(w.me, pv_pt)));
    } else if (must_release) {
      // nothing good: clear it away from our goal, towards the side with room
      commit(3, free_dir(w, (goal - w.me).angle()), 0.15, KICKER_MAX_POWER);
    }
  } else if (shot.prob > kShootProb || (d_goal < 6.0 && shot.gap > 4.0 * kPi / 180.0)) {
    commit(1, soft_aim(shot.aim), std::max(0.03, shot.gap / 4.0), shot_power());
  } else if (kTm > 0.5 && (kFront > 0.5 ? threat : std::min(threat, opp_time(w, w.me))) < kTmSafe && tm_pass.ok) {
    // little time left on the ball: pass before they arrive, to the most time to spare
    const double tol = clampd(std::atan2(0.35, v2dist(w.me, tm_pass.pt)), 0.06, 0.25);
    commit(2, (tm_pass.pt - w.me).angle(), tol, tm_pass.power);
  } else if (pass_to >= 0 && (pass_val > 0.45 + shot.prob || press < 1.0 || under_threat || must_release)) {
    // aim as exactly as the receiver needs (0.35 m at its end), not tighter
    const double tol = kTurnCost > 0.5 ? clampd(std::atan2(0.35, v2dist(w.me, pass_pt)), 0.06, 0.25) : 0.06;
    commit(2, (pass_pt - w.me).angle(), tol, pass_pw);
  } else if (must_release) {
    // a hopeful long shot (2-8 %) mostly went wide for their goal kick: roll it
    // into space for a mate first, if there is such space
    const TmPass sk = kSpaceKick > 0.5 && shot.prob <= kShootProb ? tm_space_kick(w, w.heading) : TmPass();
    if (sk.ok) {
      const double tol = clampd(std::atan2(0.5, v2dist(w.me, sk.pt)), 0.08, 0.3);
      commit(2, (sk.pt - w.me).angle(), tol, sk.power);
    }
    else if (shot.prob > 0.02) {commit(1, soft_aim(shot.aim), std::max(0.03, shot.gap / 4.0), shot_power());}
    else {commit(3, free_dir(w, (goal - w.me).angle()), 0.15, KICKER_MAX_POWER);}
  }
  if (std::getenv("V2_DEBUG")) {
    // one line per half second while holding: why it passes or not
    static double last = -1e9;
    if (w.now - last > 500.0 || v2.kick_mode != 0) {
      last = w.now;
      std::fprintf(stderr,
        "V2DBG id %d t %.1f me %.1f %.1f held %.1f press %.2f threat %.2f cands %d best_margin %.2f "
        "pass_to %d pass_val %.2f shot %.2f gap %.1f mode %d\n",
        w.my_id, w.now / 1000.0, w.me.x, w.me.y, held_s, press, threat, dbg_cands, dbg_margin,
        pass_to, pass_val, shot.prob, shot.gap * 180.0 / kPi, v2.kick_mode, tm_pass.ok ? 1 : 0, tm_pass.margin, opp_time(w, w.me));
    }
  }
  if (v2.kick_mode != 0) {
    move(0.0, 0.0, clampd(4.0 * angdiff(v2.aim_heading, w.heading), -3.75, 3.75));
    return;
  }

  const double gdir = (goal - w.me).angle();
  if (kSpaceDribble > 0.5) {
    // dribble where we keep the most seconds to spare (any direction: the base is
    // omnidirectional), progress towards goal only as a tie-breaker; with an
    // opponent close, keep the body between it and the ball (face away from it)
    constexpr double kDribbleV = 1.3;
    double best_s = -1e9, best_dir = gdir;
    for (int k = 0; k < 24; ++k) {
      const double a = k * 15.0 * kPi / 180.0;
      const V2Vec end = w.me + v2polar(1.0, a);
      if (std::fabs(end.y) > w.W / 2.0 - kDribbleEdge || std::fabs(end.x) > w.L / 2.0 - kDribbleEdge) {continue;}
      if (end.x > w.L / 2.0 - w.ga_d - 0.3 && std::fabs(end.y) < w.ga_w / 2.0 + 0.3) {continue;}
      if (in_own_penalty(w, end, 0.2)) {continue;}
      const double spare = opp_time(w, end + v2polar(0.285, a)) - 1.0 / kDribbleV;
      double s = clampd(spare, -1.0, 1.5) + kDribbleProg * std::cos(angdiff(a, gdir));
      // the dribble limit: do not wander away from where we got the ball
      if (v2dist(end, v2.gained_at) > 2.5) {s -= 0.5;}
      if (v2.dribble_valid && std::fabs(angdiff(a, v2.dribble_dir)) < 0.3) {s += 0.15;}
      if (s > best_s) {best_s = s; best_dir = a;}
    }
    v2.dribble_valid = true;
    v2.dribble_dir = best_dir;
    double face = best_dir;
    int near_k = -1;
    double near_d = 1e9;
    for (size_t k = 0; k < w.opps.size(); ++k) {
      const V2Vec v = k < w.opp_vel.size() ? w.opp_vel[k] : V2Vec();
      const double dk = v2dist(w.opps[k] + v * kTmLat, w.me);
      if (dk < near_d) {near_d = dk; near_k = static_cast<int>(k);}
    }
    if (near_k >= 0 && near_d < 1.8) {
      const V2Vec v = near_k < static_cast<int>(w.opp_vel.size()) ? w.opp_vel[near_k] : V2Vec();
      const double away = (w.me - (w.opps[near_k] + v * kTmLat)).angle();
      // face away from it, leaning towards where we go (a shield that still moves on)
      face = away + 0.5 * angdiff(best_dir, away);
      if (kShieldMate > 0.0) {
        // still shielding, but turn the back so that a free mate is in front of the
        // kicker: then the pass needs no turn, which a glued opponent would block
        double best_m = -0.5;
        for (const auto & m : w.field) {
          if (m.me) {continue;}
          const double len = v2dist(w.me, m.p);
          if (len < 1.5 || len > 9.0) {continue;}
          const double ang = (m.p - w.me).angle();
          if (std::fabs(angdiff(ang, away)) > kShieldMate) {continue;}
          const double mg = std::min(pass_margin(w, w.me, m.p), opp_time(w, m.p) - roll_time(kKickSpeed * 2.0, len));
          if (mg > best_m) {best_m = mg; face = ang;}
        }
      }
    }
    const V2Vec target = out_of_opp_goal_area(w, w.me + v2polar(1.0, best_dir));
    v2GoTo(data, w, target, face, kDribbleV, false);
    return;
  }
  // dribble: the free direction closest to the goal direction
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
  double face = best_dir;
  if (kFront > 1.5 && front_threat(w, best_dir) < kFrontShield) {
    // someone can get in front of the mouth soon: turn the mouth to where nobody
    // can get in front, still leaning towards the goal, and keep moving on
    double best_f = -1e9;
    for (int k = 0; k < 24; ++k) {
      const double a = k * 15.0 * kPi / 180.0;
      const double f = std::min(front_threat(w, a), 1.5) + 0.3 * std::cos(angdiff(a, gdir)) -
        0.2 * std::fabs(angdiff(a, w.heading)) / kPi;
      if (f > best_f) {best_f = f; face = a;}
    }
  }
  const V2Vec target = out_of_opp_goal_area(w, w.me + v2polar(1.0, best_dir));
  v2GoTo(data, w, target, face, 1.3, false);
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
  if (kGkPass > 0.5 && w.have_ball) {
    // distribute: pass to the mate with the most seconds to spare; with time on the
    // ball wait for one to get open; clear forward (never sideways into touch) only
    // when an opponent is about to arrive
    if (!v2.holding) {v2.holding = true; v2.hold_since = w.now; v2.kick_mode = 0;}
    const double held_s = (w.now - v2.hold_since) / 1000.0;
    const bool charged = w.now - v2.kicked_at > KICKER_WAIT_TIME + 100.0;
    const double spare = opp_time(w, w.me);
    if (v2.kick_mode == 4 && (w.now - v2.kick_since) / 1000.0 > 1.5) {v2.kick_mode = 0;}
    if (v2.kick_mode != 4) {
      const TmPass tp = tm_best_pass(w, w.heading);
      if (tp.ok) {
        v2.kick_mode = 4;
        v2.kick_since = w.now;
        v2.aim_heading = (tp.pt - w.me).angle();
        v2.aim_tol = clampd(std::atan2(0.35, v2dist(w.me, tp.pt)), 0.06, 0.25);
        v2.kick_power = tp.power;
      } else if (held_s > 4.0 || spare < 0.8) {
        double best_s = -1e9, best_a = 0.0;
        for (int k = -3; k <= 3; ++k) {
          const double a = k * 12.0 * kPi / 180.0;
          const V2Vec end = w.me + v2polar(5.0, a);
          double clear = 3.0;
          for (const auto & o : w.opps) {clear = std::min(clear, seg_dist(o, w.me, end));}
          const double s = clear + 0.3 * std::cos(a);
          if (s > best_s) {best_s = s; best_a = a;}
        }
        v2.kick_mode = 4;
        v2.kick_since = w.now;
        v2.aim_heading = best_a;
        v2.aim_tol = 0.12;
        v2.kick_power = KICKER_MAX_POWER;
      }
    }
    if (v2.kick_mode == 4) {
      const double err = angdiff(v2.aim_heading, w.heading + data.odometry.omega * kLatency);
      if (std::fabs(err) < v2.aim_tol && charged) {
        v2Kick(data, v2.kick_power);
        v2.kick_mode = 0;
        stop();
      } else {
        move(0.0, 0.0, clampd(4.0 * angdiff(v2.aim_heading, w.heading), -3.0, 3.0));
      }
    } else {
      // wait for an option, facing up the field
      move(0.0, 0.0, clampd(3.0 * angdiff(0.0, w.heading), -2.0, 2.0));
    }
    return;
  }
  if (kGkPass > 0.5 && !w.have_ball) {
    v2.holding = false;
    if (v2.kick_mode == 4) {v2.kick_mode = 0;}
  }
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

  // a shot coming: step onto its path (the nearest point of it), inside the goal mouth.
  // V2_GK_SLOW: also a slow ball that still rolls as far as the line (in 3D a weak
  // lob or a deflection crept in past a goalie that stood by the post)
  const double v_shot_min = kGkSlow > 0.5 ? 0.25 : 1.0;
  const double t_shot_max = kGkSlow > 0.5 ? 12.0 : 3.0;
  bool reaches = true;
  if (kGkSlow > 0.5 && bv.norm() > 0.01) {
    const double run = bv.norm() * bv.norm() / (2.0 * kBallDecel);
    reaches = run * std::fabs(bv.x) / bv.norm() > (b.x - gx) - 0.3;
  }
  if (bv.x < -v_shot_min && reaches) {
    const double t = (gx - b.x) / bv.x;
    const double yc = b.y + bv.y * t;
    if (t > 0.0 && t < t_shot_max && std::fabs(yc) < post + 0.4) {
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
  V2Vec target = on_line + (b - on_line).unit() * (depth * (1.0 - 0.5 * g_soft));
  target.x = std::max(target.x, gx + 0.25);
  target.y = clampd(target.y, -post, post) * (1.0 - 0.4 * g_soft);   // leaves the far corner open
  v2GoTo(data, w, target, (b - w.me).angle(), kVmax, false);
}

}  // namespace musashi_behavior
