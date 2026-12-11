// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// The robot side of the headless arenas (musashi_arena 2D, musashi_arena3d):
// each robot runs the real strategy code (Behavior::main through fill_world(),
// as behavior_node does) in its own forked process, because the legacy code
// keeps state in function-level statics. The world sends a Req every
// behaviour cycle and reads back a Rep.
#pragma once

#include <execinfo.h>
#include <signal.h>
#include <unistd.h>

#include <cstdio>

#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>

#include "core/behavior.h"
#include "musashi_behavior/referee.hpp"
#include "musashi_behavior/world_io.hpp"
#include "musashi_geometry/field.hpp"

namespace musashi_arena
{
using namespace musashi_behavior;  // NOLINT

constexpr int kPerTeam = 5;
constexpr int kRobots = 2 * kPerTeam;

// referee commands carried in Req::referee
enum RefCmd {kRefNone = 0, kRefStop, kRefKickoff, kRefStart, kRefThrowin, kRefGoalkick, kRefCorner,
  kRefFreekick, kRefDropball};

inline const char * ref_name(int c)
{
  static const char * names[] = {"", "STOP", "KICKOFF", "START", "THROWIN", "GOALKICK", "CORNER",
    "FREEKICK", "DROP_BALL"};
  return (c > 0 && c <= 8) ? names[c] : "";
}

// ------------------------------------------------------------------ transport
struct Req
{
  double now_ms;
  int referee;      // 0 none, 1 STOP, 2 KICKOFF, 3 START
  int referee_own;
  double x, y, yaw, vx, vy, wz;
  int ball_fresh;
  double bx, by, bvx, bvy;
  double sensor;
  int n_mates;
  MateState mates[kPerTeam];
  int n_obs;
  double obs[kRobots][2];
};

struct Rep
{
  RobotOutputs out;
  MateState state;
  int have_ball;
  int role;
  int action;
  double tx, ty;   // moveto target, map frame (debug)
};

inline bool read_all(int fd, void * buf, size_t n)
{
  char * p = static_cast<char *>(buf);
  while (n > 0) {
    const ssize_t r = ::read(fd, p, n);
    if (r <= 0) {return false;}
    p += r;
    n -= static_cast<size_t>(r);
  }
  return true;
}

inline bool write_all(int fd, const void * buf, size_t n)
{
  const char * p = static_cast<const char *>(buf);
  while (n > 0) {
    const ssize_t r = ::write(fd, p, n);
    if (r <= 0) {return false;}
    p += r;
    n -= static_cast<size_t>(r);
  }
  return true;
}

// ------------------------------------------------------------------ robot process
inline double g_now_ms = 0.0;

// "V2_A=1 V2_B=2": per-team tunables, set in the child after fork().
inline void apply_env(const std::string & spec)
{
  size_t i = 0;
  while (i < spec.size()) {
    while (i < spec.size() && spec[i] == ' ') {++i;}
    size_t j = spec.find(' ', i);
    if (j == std::string::npos) {j = spec.size();}
    const std::string kv = spec.substr(i, j - i);
    const size_t eq = kv.find('=');
    if (eq != std::string::npos) {::setenv(kv.substr(0, eq).c_str(), kv.substr(eq + 1).c_str(), 1);}
    i = j;
  }
  v2_reload_tunables();
}

inline int g_crash_id = 0;
inline void crash_handler(int sig)
{
  char msg[128];
  const int k = std::snprintf(msg, sizeof(msg), "robot %d (pid %d) crashed: signal %d at t=%.2f s\n",
    g_crash_id, static_cast<int>(::getpid()), sig, g_now_ms / 1000.0);
  if (k > 0) {(void)!::write(2, msg, static_cast<size_t>(k));}
  void * bt[64];
  backtrace_symbols_fd(bt, backtrace(bt, 64), 2);
  _exit(128 + sig);
}

[[noreturn]] inline void robot_main(int fd, int id, bool magenta, int strategy, int fixed,
  const std::string & env)
{
  g_crash_id = (magenta ? 100 : 0) + id;
  ::signal(SIGSEGV, crash_handler);
  ::signal(SIGFPE, crash_handler);
  ::signal(SIGABRT, crash_handler);
  apply_env(env);
  const auto field = musashi_geometry::field_preset("msl");
  set_field(field);
  tick_source() = [] {return g_now_ms;};
  fixed_role() = fixed;
  strategy_version() = strategy;
  behavior_printf_enabled() = false;
  const int dir = magenta ? -1 : 1;

  auto data = std::make_unique<WorldModel>();
  data->reset_field_points();
  data->id = id;
  data->color = magenta ? 1 : 0;
  data->loopTime = 1000.0 / 30.0;
  data->SRloopTime = data->loopTime;
  if (id == 1) {data->role = Role::Goalie;}
  auto behavior = std::make_unique<Behavior>();
  behavior->set_have_ball(0.43, 20.0 * DEG_TO_RAD);
  behavior->initialize(*data);

  Req q;
  while (read_all(fd, &q, sizeof(q))) {
    g_now_ms = q.now_ms;
    if (q.referee > kRefNone && q.referee <= kRefDropball) {
      const auto action = referee_to_action(ref_name(q.referee), q.referee_own != 0);
      if (action) {
        if (*action != Action::Start && *action != data->action) {data->state = State::Init;}
        data->action = *action;
      }
    }
    RobotInputs in;
    in.have_pose = true;
    in.x = q.x;
    in.y = q.y;
    in.yaw = q.yaw;
    in.have_odom = true;
    in.vx = q.vx;
    in.vy = q.vy;
    in.wz = q.wz;
    in.ball_fresh = q.ball_fresh != 0;
    in.bx = q.bx;
    in.by = q.by;
    in.bvx = q.bvx;
    in.bvy = q.bvy;
    in.have_ball_sensor = true;
    in.ball_sensor_range = q.sensor;
    in.ball_sensor_max = 0.3;
    in.mates_fresh = q.n_mates > 0;
    in.mates.assign(q.mates, q.mates + q.n_mates);
    for (int i = 0; i < q.n_obs; ++i) {in.obstacles.emplace_back(q.obs[i][0], q.obs[i][1]);}
    fill_world(*data, in, id, dir, q.now_ms);
    behavior->main(*data);
    Rep r;
    r.out = make_outputs(*data);
    r.state = make_mate_state(*data, dir);
    r.have_ball = data->haveBall;
    r.role = data->role;
    r.action = data->action;
    const auto mt = musashi_geometry::team_to_map(
      musashi_geometry::Vec2{data->moveto_position.x, data->moveto_position.y}, dir);
    r.tx = mt.x;
    r.ty = mt.y;
    if (!write_all(fd, &r, sizeof(r))) {break;}
  }
  _exit(0);
}

}  // namespace musashi_arena
