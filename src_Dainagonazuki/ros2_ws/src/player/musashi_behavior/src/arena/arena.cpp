// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// musashi_arena: headless 5 v 5 match runner for comparing strategies fast.
//
// A small 2D world that copies the rules of sim/isaac/isaac_5v5.py (start
// positions, ball holding, 2 m/s of kick speed per power step, goal and
// out-of-field handling, kick-off restart by the referee) and runs every robot's
// real strategy code (Behavior::main) through the same fill_world() that
// behavior_node uses. Each robot runs in its own forked process, because the
// legacy code keeps state in function-level statics.
//
// It is not a physics simulator: robots are discs that follow their velocity
// command, the ball is a disc with rolling friction and a simple loft model,
// and duels for the ball are decided by a contact rate. Final checks belong
// in Isaac Sim; this is for running dozens of matches in minutes.
//
//   musashi_arena --blue v1 --magenta v2 --duration 600 --seed 3 [--trace t.csv]
// prints one JSON line with the result and match statistics.
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "core/behavior.h"
#include "musashi_behavior/referee.hpp"
#include "musashi_behavior/world_io.hpp"
#include "musashi_geometry/field.hpp"

using namespace musashi_behavior;  // NOLINT

namespace
{

// ------------------------------------------------------------------ constants
constexpr int kPerTeam = 5;
constexpr int kRobots = 2 * kPerTeam;
constexpr double kPhysHz = 120.0;
constexpr int kStepsPerCycle = 4;           // behaviour at 30 Hz, like behavior_node
constexpr double kRobotR = 0.26;
constexpr double kRobotH = 0.8;             // a ball lower than this hits a robot
constexpr double kBallR = 0.11;
constexpr double kHoldDist = 0.285;         // sim/isaac/ball_hold.py
constexpr double kPocketX0 = 0.17, kPocketX1 = 0.42, kPocketY = 0.13;
constexpr double kGripAcc = 14.0;           // 6 N on a 0.43 kg ball
constexpr double kKickSpeedPerPower = 2.0;  // isaac_5v5.py
constexpr double kMaxLoftDeg = 45.0;
constexpr double kKickCooldown = 0.3;
constexpr double kViewRange = 12.0;         // sim_two_teams view_range default
constexpr double kDuelRate = 3.0;           // 1/s: a held ball pops loose under contact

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

bool read_all(int fd, void * buf, size_t n)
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

bool write_all(int fd, const void * buf, size_t n)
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
double g_now_ms = 0.0;

// "V2_A=1 V2_B=2": per-team tunables, set in the child after fork().
void apply_env(const std::string & spec)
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

[[noreturn]] void robot_main(int fd, int id, bool magenta, int strategy, int fixed,
  const std::string & env)
{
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
    if (q.referee == 1 || q.referee == 2 || q.referee == 3) {
      const char * cmd = q.referee == 1 ? "STOP" : (q.referee == 2 ? "KICKOFF" : "START");
      const auto action = referee_to_action(cmd, q.referee_own != 0);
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

// ------------------------------------------------------------------ world
struct Robot
{
  int team;   // 0 blue (attacks +x), 1 magenta
  int id;
  double x, y, yaw;
  double cvx{0}, cvy{0}, cwz{0};   // body-frame command
  double vx{0}, vy{0};             // world velocity
  double last_kick_pub{-1e9};      // behavior_node recharge gate
  double cooldown_until{-1e9};
  int fd{-1};
  pid_t pid{0};
  Rep rep{};
  std::vector<Rep> cmd_queue;      // actuation latency
  double wander_until{-1e9};       // human-like: a spell of doing something else
  double wvx{0}, wvy{0};
  bool in_contact[10]{};
};

// what a robot could see: positions of everything at one behaviour cycle
struct Snapshot
{
  double x[10], y[10], yaw[10], vx[10], vy[10];
  double bx, by, bvx, bvy;
  int held;
};

struct Ball
{
  double x{0}, y{0}, z{0}, vx{0}, vy{0}, vz{0};
  int held_by{-1};
  int strikes{0};
};

struct Stats
{
  int goals[2]{0, 0};
  int kicks[2]{0, 0};
  int shots[2]{0, 0};
  int passes[2]{0, 0};
  int passes_ok[2]{0, 0};
  double possession[2]{0, 0};
  double swarm_sum[2]{0, 0};
  double play_time{0};
  double ball_x_sum{0};
  int contacts{0};              // robot-robot contact onsets (any)
  int hard[2]{0, 0};            // hard contacts (> 1.5 m/s closing), by the faster-moving side
  int chain_cur[2]{0, 0};
  int chain_max[2]{0, 0};
  int chains3[2]{0, 0};         // spells of 3+ completed passes in a row
  double shot_dist_sum[2]{0, 0};
  int long_goals[2]{0, 0};      // goals from shots taken beyond 7 m
};

// a team's "human-like" overlay: slower, less exact, less predictable
struct Style
{
  double human{0.0};            // 0 = robot as coded, 1 = very human-like
};

}  // namespace

int main(int argc, char ** argv)
{
  std::string blue = "v1", magenta = "v1", trace_path;
  double duration = 600.0;
  unsigned seed = 1;
  int fixed = 0;
  double ball_decel = 0.6;
  double out_margin = 0.11;   // ball fully over a line = out (isaac_5v5.py used 1.0)
  // robustness: sensing and actuation errors applied to every robot
  double noise_pos = 0.0;      // [m] sd of self and obstacle positions
  double noise_ball = 0.0;     // [m] sd of the ball position at 5 m (grows with distance)
  double ball_drop = 0.0;      // chance per cycle that a robot does not see the ball
  int obs_delay = 0;           // cycles (33 ms) of perception latency
  int cmd_delay = 0;           // cycles of actuation latency
  double kick_err = 0.0;       // [deg] sd of the kick direction
  std::string env_team[2];
  Style style[2];
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string k = argv[i], v = argv[i + 1];
    if (k == "--blue") {blue = v;}
    else if (k == "--magenta") {magenta = v;}
    else if (k == "--duration") {duration = std::atof(v.c_str());}
    else if (k == "--seed") {seed = static_cast<unsigned>(std::atoi(v.c_str()));}
    else if (k == "--fixed-role") {fixed = std::atoi(v.c_str());}
    else if (k == "--trace") {trace_path = v;}
    else if (k == "--ball-decel") {ball_decel = std::atof(v.c_str());}
    else if (k == "--out-margin") {out_margin = std::atof(v.c_str());}
    else if (k == "--noise-pos") {noise_pos = std::atof(v.c_str());}
    else if (k == "--noise-ball") {noise_ball = std::atof(v.c_str());}
    else if (k == "--ball-drop") {ball_drop = std::atof(v.c_str());}
    else if (k == "--obs-delay") {obs_delay = std::atoi(v.c_str());}
    else if (k == "--cmd-delay") {cmd_delay = std::atoi(v.c_str());}
    else if (k == "--kick-err") {kick_err = std::atof(v.c_str());}
    else if (k == "--blue-env") {env_team[0] = v;}
    else if (k == "--magenta-env") {env_team[1] = v;}
    else if (k == "--blue-human") {style[0].human = std::atof(v.c_str());}
    else if (k == "--magenta-human") {style[1].human = std::atof(v.c_str());}
    else {std::fprintf(stderr, "unknown option %s\n", k.c_str()); return 2;}
  }
  auto strat = [](const std::string & s) {return (s == "v2" || s == "2") ? 2 : 1;};
  const auto field = musashi_geometry::field_preset("msl");
  const double L = field.length, W = field.width, GW = field.goal_width;
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  std::normal_distribution<double> N01(0.0, 1.0);
  std::uniform_real_distribution<double> U01(0.0, 1.0);

  // --- robots and their processes ---
  std::vector<Robot> robots;
  auto start_pose = [&](int team, int rid, double & x, double & y, double & yaw) {
      const double side = team == 0 ? -1.0 : 1.0;
      if (rid == 1) {x = side * (L / 2.0 - 0.5); y = 0.0;}
      else {
        x = side * (1.5 + 1.2 * ((rid - 2) / 2));
        y = 2.0 * ((rid % 2) ? 1 : -1);
      }
      yaw = team == 0 ? 0.0 : M_PI;
    };
  for (int team = 0; team < 2; ++team) {
    for (int rid = 1; rid <= kPerTeam; ++rid) {
      Robot r;
      r.team = team;
      r.id = rid;
      start_pose(team, rid, r.x, r.y, r.yaw);
      int sv[2];
      if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv) != 0) {std::perror("socketpair"); return 1;}
      std::fflush(stdout);
      const pid_t pid = fork();
      if (pid == 0) {
        ::close(sv[0]);
        for (auto & o : robots) {::close(o.fd);}
        robot_main(sv[1], rid, team == 1, strat(team == 0 ? blue : magenta), fixed, env_team[team]);
      }
      ::close(sv[1]);
      r.fd = sv[0];
      r.pid = pid;
      robots.push_back(r);
    }
  }

  Ball ball;
  Stats st;
  FILE * trace = trace_path.empty() ? nullptr : std::fopen(trace_path.c_str(), "w");
  if (trace) {
    std::fprintf(trace, "t,bx,by,bz");
    for (const auto & r : robots) {
      const char * tn = r.team ? "m" : "b";
      std::fprintf(trace, ",%s%d_x,%s%d_y,%s%d_yaw,%s%d_role,%s%d_act,%s%d_tx,%s%d_ty", tn, r.id,
        tn, r.id, tn, r.id, tn, r.id, tn, r.id, tn, r.id, tn, r.id);
    }
    std::fprintf(trace, "\n");
  }

  auto reset_kickoff = [&]() {
      for (auto & r : robots) {
        start_pose(r.team, r.id, r.x, r.y, r.yaw);
        r.x += 0.05 * U(rng);
        r.y += 0.05 * U(rng);
        r.vx = r.vy = r.cvx = r.cvy = r.cwz = 0.0;
      }
      ball = Ball();
    };

  // referee schedule: (time, command, team the command is for)
  struct RefEv {double t; int cmd; int team;};
  std::vector<RefEv> ref = {{0.0, 1, -1}, {1.0, 2, static_cast<int>(seed % 2)}, {5.0, 3, -1}};
  bool in_play = false;
  int last_kicker_team = -1, last_kicker = -1;
  bool last_kick_was_shot = false;
  double last_shot_dist = 0.0;
  int last_shot_team = -1;

  std::vector<Snapshot> history;
  const double dt = 1.0 / kPhysHz;
  const long total_steps = static_cast<long>(duration * kPhysHz);
  int pending_ref = 0, pending_team = -1;
  for (long step = 0; step <= total_steps; ++step) {
    const double t = step * dt;
    for (size_t k = 0; k < ref.size();) {
      if (ref[k].t <= t) {
        pending_ref = ref[k].cmd;
        pending_team = ref[k].team;
        if (ref[k].cmd == 3) {in_play = true;}
        if (ref[k].cmd == 1) {in_play = false;}
        ref.erase(ref.begin() + static_cast<long>(k));
      } else {++k;}
    }

    // ---------------- behaviour cycle ----------------
    if (step % kStepsPerCycle == 0) {
      Snapshot now_snap;
      for (size_t i = 0; i < robots.size(); ++i) {
        now_snap.x[i] = robots[i].x; now_snap.y[i] = robots[i].y; now_snap.yaw[i] = robots[i].yaw;
        now_snap.vx[i] = robots[i].vx; now_snap.vy[i] = robots[i].vy;
      }
      now_snap.bx = ball.x; now_snap.by = ball.y; now_snap.held = ball.held_by;
      now_snap.bvx = ball.held_by >= 0 ? robots[ball.held_by].vx : ball.vx;
      now_snap.bvy = ball.held_by >= 0 ? robots[ball.held_by].vy : ball.vy;
      history.push_back(now_snap);
      if (history.size() > 64) {history.erase(history.begin());}
      std::vector<Rep> prev(robots.size());
      for (size_t i = 0; i < robots.size(); ++i) {prev[i] = robots[i].rep;}
      for (size_t i = 0; i < robots.size(); ++i) {
        const Robot & r = robots[i];
        Req q{};
        const int hd = obs_delay + static_cast<int>(std::lround(style[r.team].human * 6.0));
        const Snapshot & sn = history[history.size() - 1 - std::min<size_t>(hd, history.size() - 1)];
        q.now_ms = t * 1000.0;
        q.referee = pending_ref;
        q.referee_own = (pending_team == r.team) ? 1 : 0;
        // own pose: localisation error (odometry keeps it current, so no latency)
        q.x = r.x + noise_pos * N01(rng);
        q.y = r.y + noise_pos * N01(rng);
        q.yaw = r.yaw + 0.5 * noise_pos * N01(rng);
        q.vx = r.cvx;
        q.vy = r.cvy;
        q.wz = r.cwz;
        const double bd = std::hypot(sn.bx - r.x, sn.by - r.y);
        const bool own_ball = ball.held_by == static_cast<int>(i);
        q.ball_fresh = (bd <= kViewRange && (own_ball || U01(rng) >= ball_drop)) ? 1 : 0;
        const double bs = noise_ball * (0.2 + bd / 5.0);
        q.bx = own_ball ? ball.x : sn.bx + bs * N01(rng);
        q.by = own_ball ? ball.y : sn.by + bs * N01(rng);
        q.bvx = sn.bvx + 2.0 * bs * N01(rng);
        q.bvy = sn.bvy + 2.0 * bs * N01(rng);
        q.sensor = own_ball ? 0.05 : INFINITY;
        q.n_mates = 0;
        if (step > 0) {
          for (size_t j = 0; j < robots.size(); ++j) {
            if (robots[j].team == r.team) {q.mates[q.n_mates++] = prev[j].state;}
          }
        }
        q.n_obs = 0;
        for (size_t j = 0; j < robots.size(); ++j) {
          if (j == i) {continue;}
          if (std::hypot(sn.x[j] - r.x, sn.y[j] - r.y) > kViewRange) {continue;}
          q.obs[q.n_obs][0] = sn.x[j] + noise_pos * N01(rng);
          q.obs[q.n_obs][1] = sn.y[j] + noise_pos * N01(rng);
          ++q.n_obs;
        }
        write_all(r.fd, &q, sizeof(q));
      }
      pending_ref = 0;
      for (size_t i = 0; i < robots.size(); ++i) {
        Robot & r = robots[i];
        Rep fresh;
        if (!read_all(r.fd, &fresh, sizeof(fresh))) {std::fprintf(stderr, "robot died\n"); return 1;}
        r.cmd_queue.push_back(fresh);
        const size_t lag = static_cast<size_t>(cmd_delay + std::lround(style[r.team].human * 3.0));
        while (r.cmd_queue.size() > lag + 1) {r.cmd_queue.erase(r.cmd_queue.begin());}
        r.rep = r.cmd_queue.front();
        r.rep.state = fresh.state;   // team messages are not held back by the motors
        r.cvx = r.rep.out.vx;
        r.cvy = r.rep.out.vy;
        r.cwz = r.rep.out.vr;
        // human-like: now and then a field player does its own thing for a moment
        const double hu = style[r.team].human;
        if (hu > 0.0 && r.id != 1 && in_play) {
          if (t > r.wander_until && U01(rng) < 0.12 * hu * kStepsPerCycle / kPhysHz) {
            r.wander_until = t + 0.5 + 1.5 * U01(rng);
            const double a = U(rng) * M_PI, sp = 1.5 * U01(rng);
            r.wvx = sp * std::cos(a);
            r.wvy = sp * std::sin(a);
          }
          if (t < r.wander_until && ball.held_by != static_cast<int>(i)) {
            const double c = std::cos(r.yaw), sn2 = std::sin(r.yaw);
            r.cvx = c * r.wvx + sn2 * r.wvy;
            r.cvy = -sn2 * r.wvx + c * r.wvy;
          }
        }
      }
      // kicks (behavior_node recharge gate, then the sim needs the ball in the mouth)
      for (size_t i = 0; i < robots.size(); ++i) {
        Robot & r = robots[i];
        if (r.rep.out.kick_power <= 0 || t - r.last_kick_pub <= 3.0) {continue;}
        r.last_kick_pub = t;
        if (ball.held_by != static_cast<int>(i)) {continue;}
        const double speed = kKickSpeedPerPower * r.rep.out.kick_power;
        const double h = std::max(1, r.rep.out.kick_height);
        const double loft = kMaxLoftDeg * M_PI / 180.0 * std::clamp(h - 1.0, 0.0, 7.0) / 7.0;
        const double err = (kick_err + 10.0 * style[r.team].human) * M_PI / 180.0 * N01(rng);
        const double c = std::cos(r.yaw + err), s = std::sin(r.yaw + err);
        ball.vx = r.vx + speed * std::cos(loft) * c;
        ball.vy = r.vy + speed * std::cos(loft) * s;
        ball.vz = speed * std::sin(loft);
        ball.x = r.x + (kHoldDist + 0.01) * c;
        ball.y = r.y + (kHoldDist + 0.01) * s;
        ball.held_by = -1;
        r.cooldown_until = t + kKickCooldown;
        if (in_play) {
          st.kicks[r.team]++;
          // a shot if the kick heads into the opponent goal mouth (+ 0.5 m)
          const double gx = r.team == 0 ? L / 2.0 : -L / 2.0;
          bool shot = false;
          if ((gx - ball.x) * ball.vx > 0.0) {
            const double tt = (gx - ball.x) / ball.vx;
            shot = std::fabs(ball.y + ball.vy * tt) < GW / 2.0 + 0.5;
          }
          last_kick_was_shot = shot;
          if (shot) {
            st.shots[r.team]++;
            last_shot_dist = std::hypot(gx - r.x, r.y);
            last_shot_team = r.team;
            st.shot_dist_sum[r.team] += last_shot_dist;
            st.chain_cur[r.team] = 0;
          } else {st.passes[r.team]++;}
          last_kicker_team = r.team;
          last_kicker = static_cast<int>(i);
        }
      }
      if (trace && step % (kStepsPerCycle * 3) == 0) {
        std::fprintf(trace, "%.2f,%.3f,%.3f,%.2f", t, ball.x, ball.y, ball.z);
        for (const auto & r : robots) {
          std::fprintf(trace, ",%.3f,%.3f,%.3f,%d,%d,%.2f,%.2f", r.x, r.y, r.yaw, r.rep.role,
            r.rep.action, r.rep.tx, r.rep.ty);
        }
        std::fprintf(trace, "\n");
      }
    }

    // ---------------- robots ----------------
    for (auto & r : robots) {
      const double c = std::cos(r.yaw), s = std::sin(r.yaw);
      r.vx = c * r.cvx - s * r.cvy;
      r.vy = s * r.cvx + c * r.cvy;
      r.x = std::clamp(r.x + r.vx * dt, -L / 2.0 - 1.0, L / 2.0 + 1.0);
      r.y = std::clamp(r.y + r.vy * dt, -W / 2.0 - 1.0, W / 2.0 + 1.0);
      r.yaw = std::atan2(std::sin(r.yaw + r.cwz * dt), std::cos(r.yaw + r.cwz * dt));
    }
    for (size_t i = 0; i < robots.size(); ++i) {
      for (size_t j = i + 1; j < robots.size(); ++j) {
        const double dx = robots[j].x - robots[i].x, dy = robots[j].y - robots[i].y;
        const double d = std::hypot(dx, dy);
        const bool touching = d < 2.0 * kRobotR + 0.02;
        if (touching && !robots[i].in_contact[j] && in_play) {
          st.contacts++;
          const double rvx = robots[i].vx - robots[j].vx, rvy = robots[i].vy - robots[j].vy;
          const double closing = d > 1e-6 ? (rvx * dx + rvy * dy) / d : 0.0;
          if (closing > 1.5) {
            // the robot moving faster towards the other is the one that hit
            const double vi = d > 1e-6 ? (robots[i].vx * dx + robots[i].vy * dy) / d : 0.0;
            const double vj = d > 1e-6 ? -(robots[j].vx * dx + robots[j].vy * dy) / d : 0.0;
            st.hard[vi >= vj ? robots[i].team : robots[j].team]++;
          }
        }
        robots[i].in_contact[j] = touching;
        if (d < 2.0 * kRobotR && d > 1e-6) {
          const double push = (2.0 * kRobotR - d) / 2.0;
          robots[i].x -= dx / d * push;
          robots[i].y -= dy / d * push;
          robots[j].x += dx / d * push;
          robots[j].y += dy / d * push;
        }
      }
    }

    // ---------------- ball ----------------
    if (ball.held_by >= 0) {
      Robot & h = robots[ball.held_by];
      const double c = std::cos(h.yaw), s = std::sin(h.yaw);
      const double nx = h.x + kHoldDist * c, ny = h.y + kHoldDist * s;
      const double nvx = h.vx - h.cwz * kHoldDist * s, nvy = h.vy + h.cwz * kHoldDist * c;
      const double acc = std::hypot(nvx - ball.vx, nvy - ball.vy) / dt;
      ball.strikes = acc > kGripAcc ? ball.strikes + 1 : 0;
      bool lose = ball.strikes > 2;
      // a duel: another robot pressing on the held ball
      int presser = -1;
      for (size_t j = 0; j < robots.size(); ++j) {
        if (static_cast<int>(j) == ball.held_by) {continue;}
        if (std::hypot(nx - robots[j].x, ny - robots[j].y) < kRobotR + kBallR + 0.03) {presser = static_cast<int>(j);}
      }
      if (presser >= 0 && std::uniform_real_distribution<double>(0, 1)(rng) < kDuelRate * dt) {lose = true;}
      if (lose) {
        const double a = U(rng) * M_PI;
        double bvx = nvx, bvy = nvy;
        if (presser >= 0) {bvx = 0.5 * (nvx + robots[presser].vx); bvy = 0.5 * (nvy + robots[presser].vy);}
        ball.vx = bvx + 0.8 * std::cos(a);
        ball.vy = bvy + 0.8 * std::sin(a);
        h.cooldown_until = t + kKickCooldown;
        ball.held_by = -1;
        ball.strikes = 0;
      } else {
        ball.x = nx;
        ball.y = ny;
        ball.vx = nvx;
        ball.vy = nvy;
        ball.z = ball.vz = 0.0;
      }
    } else {
      if (ball.z > 0.0 || ball.vz > 0.0) {
        ball.vz -= 9.81 * dt;
        ball.z += ball.vz * dt;
        if (ball.z <= 0.0) {
          ball.z = 0.0;
          ball.vz = std::fabs(ball.vz) > 1.0 ? -ball.vz * 0.5 : 0.0;
        }
      } else {
        const double v = std::hypot(ball.vx, ball.vy);
        if (v > 0.0) {
          const double nv = std::max(0.0, v - ball_decel * dt);
          ball.vx *= nv / v;
          ball.vy *= nv / v;
        }
      }
      ball.x += ball.vx * dt;
      ball.y += ball.vy * dt;
      // robots are ~0.8 m tall: a ball below that hits the body (a lob must clear it)
      if (ball.z < kRobotH) {
        for (size_t i = 0; i < robots.size(); ++i) {
          Robot & r = robots[i];
          const double dx = ball.x - r.x, dy = ball.y - r.y;
          const double c = std::cos(r.yaw), s = std::sin(r.yaw);
          const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
          const bool mouth = lx > kPocketX0 - 0.05 && std::fabs(ly) < kPocketY;
          if (ball.z < 0.3 && mouth && lx < kPocketX1 && t >= r.cooldown_until) {
            const double rvx = ball.vx - r.vx, rvy = ball.vy - r.vy;
            if (std::hypot(rvx, rvy) < 4.0 && lx > kPocketX0) {
              ball.held_by = static_cast<int>(i);
              ball.strikes = 0;
              if (in_play && last_kicker_team >= 0) {
                if (!last_kick_was_shot && static_cast<int>(i) != last_kicker &&
                  r.team == last_kicker_team)
                {
                  st.passes_ok[r.team]++;
                  const int c = ++st.chain_cur[r.team];
                  st.chain_max[r.team] = std::max(st.chain_max[r.team], c);
                  if (c == 3) {st.chains3[r.team]++;}
                }
                last_kicker_team = -1;
              }
              if (in_play) {st.chain_cur[1 - r.team] = 0;}
              break;
            }
          }
          const double d = std::hypot(dx, dy);
          if ((!mouth || ball.z >= 0.3) && d < kRobotR + kBallR && d > 1e-6) {
            const double nx = dx / d, ny = dy / d;
            ball.x = r.x + nx * (kRobotR + kBallR);
            ball.y = r.y + ny * (kRobotR + kBallR);
            const double rvn = (ball.vx - r.vx) * nx + (ball.vy - r.vy) * ny;
            if (rvn < 0.0) {
              ball.vx -= 1.4 * rvn * nx;
              ball.vy -= 1.4 * rvn * ny;
            }
          }
        }
      }
    }

    // ---------------- statistics ----------------
    if (in_play) {
      st.play_time += dt;
      st.ball_x_sum += ball.x * dt;
      if (ball.held_by >= 0) {st.possession[robots[ball.held_by].team] += dt;}
      for (int team = 0; team < 2; ++team) {
        int n = 0;
        for (const auto & r : robots) {
          if (r.team == team && r.id != 1 && std::hypot(r.x - ball.x, r.y - ball.y) < 1.5) {++n;}
        }
        st.swarm_sum[team] += n * dt;
      }
    }

    // ---------------- goal / out ----------------
    if (std::fabs(ball.x) > L / 2.0 + kBallR && std::fabs(ball.y) < GW / 2.0 && ball.z < 1.0 &&
      ball.held_by < 0)
    {
      const int scorer = ball.x > 0 ? 0 : 1;   // blue attacks +x
      if (in_play) {
        st.goals[scorer]++;
        if (last_shot_team == scorer && last_shot_dist > 7.0) {st.long_goals[scorer]++;}
      }
      st.chain_cur[0] = st.chain_cur[1] = 0;
      last_shot_team = -1;
      if (trace) {std::fprintf(stderr, "GOAL t=%.1f %s\n", t, scorer == 0 ? "blue" : "magenta");}
      reset_kickoff();
      in_play = false;
      ref.push_back({t, 1, -1});
      ref.push_back({t + 2.0, 2, 1 - scorer});
      ref.push_back({t + 6.0, 3, -1});
    } else if (ball.held_by < 0 &&
      (std::fabs(ball.x) > L / 2.0 + out_margin || std::fabs(ball.y) > W / 2.0 + out_margin))
    {
      ball = Ball();   // out: back to the centre spot, play on (no throw-ins in the sim)
    }
  }

  for (auto & r : robots) {::close(r.fd);}
  for (auto & r : robots) {waitpid(r.pid, nullptr, 0);}
  if (trace) {std::fclose(trace);}

  const double pt = std::max(1e-9, st.play_time);
  std::printf(
    "{\"blue\":\"%s\",\"magenta\":\"%s\",\"seed\":%u,\"duration\":%.0f,"
    "\"goals\":[%d,%d],\"shots\":[%d,%d],\"kicks\":[%d,%d],\"passes\":[%d,%d],"
    "\"passes_ok\":[%d,%d],\"possession\":[%.3f,%.3f],\"swarm\":[%.3f,%.3f],"
    "\"ball_x_mean\":%.3f,\"play_time\":%.1f,\"contacts\":%d,\"hard\":[%d,%d],"
    "\"chain_max\":[%d,%d],\"chains3\":[%d,%d],\"shot_dist\":[%.2f,%.2f],"
    "\"long_goals\":[%d,%d]}\n",
    blue.c_str(), magenta.c_str(), seed, duration, st.goals[0], st.goals[1], st.shots[0],
    st.shots[1], st.kicks[0], st.kicks[1], st.passes[0], st.passes[1], st.passes_ok[0],
    st.passes_ok[1], st.possession[0] / pt, st.possession[1] / pt, st.swarm_sum[0] / pt,
    st.swarm_sum[1] / pt, st.ball_x_sum / pt, st.play_time, st.contacts, st.hard[0], st.hard[1],
    st.chain_max[0], st.chain_max[1], st.chains3[0], st.chains3[1],
    st.shot_dist_sum[0] / std::max(1, st.shots[0]), st.shot_dist_sum[1] / std::max(1, st.shots[1]),
    st.long_goals[0], st.long_goals[1]);
  return 0;
}
