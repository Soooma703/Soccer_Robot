// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// musashi_arena3d: headless 5 v 5 match runner in 3D physics (MuJoCo, CPU only).
//
// The scene is sim/mujoco/msl_5v5.xml (made by sim/mujoco/make_model.py from the
// same field yaml and the same robot colliders as sim/isaac/isaac_5v5.py). The
// world copies the Isaac scene step by step:
//   - robots: planar bodies (x, y, yaw; Isaac locks roll, pitch and height) whose
//     velocity is set from cmd_vel before every physics step, with the same
//     acceleration limits as fast_robot.HolonomicDriver; contacts stay physical
//   - ball holding: the capped spring-damper force and spin torque of
//     sim/isaac/ball_hold.py, applied every physics step
//   - kick: the ball is put just ahead of the mouth with 2 m/s per power step and
//     no spin, so it slides, then rolls (5/7 of the speed), as in Isaac
//   - ball damping: PhysX linear 0.1/s and angular 0.3/s (field_builder.add_ball)
//   - goal: ball over the line between the posts and under the bar, then kick-off
//     positions; out of the field: STOP, then a throw-in, goal kick or corner for
//     the other team from where the ball left (--isaac-out 1: Isaac's centre spot)
// Every robot runs the real strategy code in its own process (arena/robot_link.hpp).
//
//   musashi_arena3d --model sim/mujoco/msl_5v5.xml --blue v2 --magenta v1 --duration 300 --seed 3
//       [--trace t.csv] [--events e.jsonl]
//   musashi_arena3d --model ... --script scenario.txt --trace t.csv   (scripted robots, no strategy)
// prints one JSON line with the result and match statistics.
#include <mujoco/mujoco.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "arena/robot_link.hpp"

using namespace musashi_arena;  // NOLINT

namespace
{

constexpr double kBehaviourHz = 30.0;
constexpr double kBallR = 0.11;
// sim/isaac/ball_hold.py
constexpr double kHoldDist = 0.285;
constexpr double kPocketX0 = 0.17, kPocketX1 = 0.42, kPocketY = 0.13, kPocketZ = 0.20;
constexpr double kHoldK = 150.0, kHoldC = 16.0, kHoldMaxF = 6.0;
constexpr double kSpinK = 0.02, kSpinMax = 0.05;
constexpr double kHeldTol = 0.06;
constexpr double kKickCooldown = 0.3;
// sim/isaac/isaac_5v5.py
constexpr double kKickSpeedPerPower = 2.0;
constexpr double kMaxLoftDeg = 45.0;
// sim/isaac/fast_robot.py HolonomicDriver
constexpr double kMaxAcc = 3.0, kMaxAlpha = 10.0;
// PhysX damping of the ball
constexpr double kBallLinDamp = 0.1, kBallAngDamp = 0.3;
// tools/isaac_stats.py: a robot touches the ball
constexpr double kTouch = 0.26 + 0.11 + 0.04;
constexpr double kViewRange = 12.0;

struct Robot
{
  int team;   // 0 blue (attacks +x), 1 magenta
  int id;
  int jx, jy, jyaw;           // qpos addresses
  int vx_adr, vy_adr, vyaw_adr;
  int body;
  std::array<double, 3> cmd{0, 0, 0};   // body-frame command
  std::array<double, 3> vel{0, 0, 0};   // body-frame velocity after acceleration limits
  double last_kick_pub{-1e9};
  double cooldown{0.0};
  bool held{false};
  bool touching{false};
  int fd{-1};
  pid_t pid{0};
  Rep rep{};
  std::vector<Rep> cmd_queue;
  double wander_until{-1e9};
  double wvx{0}, wvy{0};
};

struct Snapshot
{
  double x[kRobots], y[kRobots], vx[kRobots], vy[kRobots];
  double bx, by, bvx, bvy;
};

struct Stats
{
  int goals[2]{0, 0};
  int kicks[2]{0, 0};
  int shots[2]{0, 0};
  int passes[2]{0, 0};
  int passes_ok[2]{0, 0};
  int passes_cut[2]{0, 0};      // the next robot to touch the ball was an opponent
  int passes_out[2]{0, 0};
  double possession[2]{0, 0};   // a robot of the team holds the ball
  int steals[2]{0, 0};          // the team got the ball in its mouth after the other team held it (open play)
  double control[2]{0, 0};      // the team touched the ball last
  double play_time{0};
  double ball_x_sum{0};
  int touches[2]{0, 0};         // open play
  int restart_touches[2]{0, 0}; // the restart taker's touches before its first kick
  int gains[2]{0, 0};
  int restart_fouls[2]{0, 0};   // touched the ball at the other team's restart before it was played           // open play: the team touched the ball after the other team did
  double first_touch[2]{-1, -1};
  int contacts{0};
  int hard[2]{0, 0};
  int chain_cur[2]{0, 0};
  int chain_max[2]{0, 0};
  int chains3[2]{0, 0};
  int outs[2]{0, 0};            // the team touched the ball last before it went out
  int restarts[2]{0, 0};        // restarts awarded to the team (throw-in, goal kick, corner)
  int lofted[2]{0, 0};          // kicks that left the ground (> 0.3 m high)
  double shot_dist_sum[2]{0, 0};
  double max_ball_z{0};
};

struct ScriptCmd
{
  double t;
  int robot;   // index 0-9
  double vx, vy, wz;
  int kick, height;
};

std::string vname(int s) {return s == 2 ? "v2" : "v1";}

}  // namespace

int main(int argc, char ** argv)
{
  std::string blue = "v1", magenta = "v1", trace_path, events_path, script_path;
  std::string model_path = "sim/mujoco/msl_5v5.xml";
  double duration = 300.0;
  unsigned seed = 1;
  int fixed = 0;
  int isaac_out = 0;
  double noise_pos = 0.0, noise_ball = 0.0, ball_drop = 0.0, kick_err = 0.0;
  int obs_delay = 0, cmd_delay = 0;
  double kick_scale = 1.0;      // calibration knob: kick speed per power relative to Isaac
  double trace_dt = 0.1;
  std::string env_team[2];
  double human[2] = {0.0, 0.0};
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string k = argv[i], v = argv[i + 1];
    if (k == "--blue") {blue = v;}
    else if (k == "--magenta") {magenta = v;}
    else if (k == "--model") {model_path = v;}
    else if (k == "--duration") {duration = std::atof(v.c_str());}
    else if (k == "--seed") {seed = static_cast<unsigned>(std::atoi(v.c_str()));}
    else if (k == "--fixed-role") {fixed = std::atoi(v.c_str());}
    else if (k == "--trace") {trace_path = v;}
    else if (k == "--trace-dt") {trace_dt = std::atof(v.c_str());}
    else if (k == "--events") {events_path = v;}
    else if (k == "--script") {script_path = v;}
    else if (k == "--isaac-out") {isaac_out = std::atoi(v.c_str());}
    else if (k == "--noise-pos") {noise_pos = std::atof(v.c_str());}
    else if (k == "--noise-ball") {noise_ball = std::atof(v.c_str());}
    else if (k == "--ball-drop") {ball_drop = std::atof(v.c_str());}
    else if (k == "--obs-delay") {obs_delay = std::atoi(v.c_str());}
    else if (k == "--cmd-delay") {cmd_delay = std::atoi(v.c_str());}
    else if (k == "--kick-err") {kick_err = std::atof(v.c_str());}
    else if (k == "--kick-scale") {kick_scale = std::atof(v.c_str());}
    else if (k == "--blue-env") {env_team[0] = v;}
    else if (k == "--magenta-env") {env_team[1] = v;}
    else if (k == "--blue-human") {human[0] = std::atof(v.c_str());}
    else if (k == "--magenta-human") {human[1] = std::atof(v.c_str());}
    else {std::fprintf(stderr, "unknown option %s\n", k.c_str()); return 2;}
  }
  auto strat = [](const std::string & s) {return (s == "v2" || s == "2") ? 2 : 1;};
  const int team_strat[2] = {strat(blue), strat(magenta)};
  const auto field = musashi_geometry::field_preset("msl");
  const double L = field.length, W = field.width, GW = field.goal_width;
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  std::normal_distribution<double> N01(0.0, 1.0);
  std::uniform_real_distribution<double> U01(0.0, 1.0);

  // --- scripted mode: robots follow a command file instead of the strategy ---
  const bool scripted = !script_path.empty();
  std::vector<ScriptCmd> script;
  std::map<int, std::array<double, 3>> script_init;
  std::array<double, 6> script_ball{0, 6.5, kBallR, 0, 0, 0};   // out of the way unless set
  if (scripted) {
    std::ifstream f(script_path);
    if (!f) {std::fprintf(stderr, "cannot read %s\n", script_path.c_str()); return 2;}
    std::string line;
    while (std::getline(f, line)) {
      if (line.empty() || line[0] == '#') {continue;}
      std::istringstream ss(line);
      std::string kind;
      ss >> kind;
      if (kind == "init") {int r; double x, y, yaw; ss >> r >> x >> y >> yaw; script_init[r] = {x, y, yaw};}
      else if (kind == "ball") {for (auto & v : script_ball) {ss >> v;}}
      else if (kind == "end") {ss >> duration;}
      else if (kind == "cmd") {
        ScriptCmd c{};
        ss >> c.t >> c.robot >> c.vx >> c.vy >> c.wz >> c.kick >> c.height;
        script.push_back(c);
      }
    }
    std::sort(script.begin(), script.end(), [](auto & a, auto & b) {return a.t < b.t;});
  }

  // --- physics ---
  char err[1000] = "";
  mjModel * m = mj_loadXML(model_path.c_str(), nullptr, err, sizeof(err));
  if (!m) {std::fprintf(stderr, "model: %s\n", err); return 1;}
  mjData * d = mj_makeData(m);
  const double dt = m->opt.timestep;
  const int steps_per_cycle = std::max(1, static_cast<int>(std::lround(1.0 / kBehaviourHz / dt)));
  const int ball_j = mj_name2id(m, mjOBJ_JOINT, "ball");
  const int bq = m->jnt_qposadr[ball_j], bv = m->jnt_dofadr[ball_j];
  const int ball_body = mj_name2id(m, mjOBJ_BODY, "ball");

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
  std::vector<int> body_owner(m->nbody, -1);
  for (int team = 0; team < 2; ++team) {
    for (int rid = 1; rid <= kPerTeam; ++rid) {
      Robot r;
      r.team = team;
      r.id = rid;
      const std::string nm = std::string(team ? "m" : "b") + std::to_string(rid);
      const int jx = mj_name2id(m, mjOBJ_JOINT, (nm + "_x").c_str());
      const int jy = mj_name2id(m, mjOBJ_JOINT, (nm + "_y").c_str());
      const int jw = mj_name2id(m, mjOBJ_JOINT, (nm + "_yaw").c_str());
      if (jx < 0 || jy < 0 || jw < 0) {std::fprintf(stderr, "model lacks robot %s\n", nm.c_str()); return 1;}
      r.jx = m->jnt_qposadr[jx]; r.jy = m->jnt_qposadr[jy]; r.jyaw = m->jnt_qposadr[jw];
      r.vx_adr = m->jnt_dofadr[jx]; r.vy_adr = m->jnt_dofadr[jy]; r.vyaw_adr = m->jnt_dofadr[jw];
      r.body = mj_name2id(m, mjOBJ_BODY, nm.c_str());
      body_owner[r.body] = static_cast<int>(robots.size());
      if (!scripted) {
        int sv[2];
        if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv) != 0) {std::perror("socketpair"); return 1;}
        std::fflush(stdout);
        const pid_t pid = fork();
        if (pid == 0) {
          ::close(sv[0]);
          for (auto & o : robots) {::close(o.fd);}
          robot_main(sv[1], rid, team == 1, team_strat[team], fixed, env_team[team]);
        }
        ::close(sv[1]);
        r.fd = sv[0];
        r.pid = pid;
      }
      robots.push_back(r);
    }
  }
  const int n = static_cast<int>(robots.size());
  auto rx = [&](int i) {return d->qpos[robots[i].jx];};
  auto ry = [&](int i) {return d->qpos[robots[i].jy];};
  auto ryaw = [&](int i) {return d->qpos[robots[i].jyaw];};
  auto set_ball = [&](double x, double y, double z, double vx, double vy, double vz) {
      d->qpos[bq] = x; d->qpos[bq + 1] = y; d->qpos[bq + 2] = z;
      d->qpos[bq + 3] = 1; d->qpos[bq + 4] = d->qpos[bq + 5] = d->qpos[bq + 6] = 0;
      d->qvel[bv] = vx; d->qvel[bv + 1] = vy; d->qvel[bv + 2] = vz;
      d->qvel[bv + 3] = d->qvel[bv + 4] = d->qvel[bv + 5] = 0;
    };
  auto reset_kickoff = [&]() {
      for (int i = 0; i < n; ++i) {
        Robot & r = robots[i];
        double x, y, yaw;
        start_pose(r.team, r.id, x, y, yaw);
        if (scripted) {
          auto it = script_init.find(i);
          if (it == script_init.end()) {x = 30.0 + i; y = 30.0;}   // parked far away
          else {x = it->second[0]; y = it->second[1]; yaw = it->second[2];}
        } else {
          // a few cm and degrees of difference, so matches with the same line-up differ (as in the 2D arena)
          x += 0.05 * U(rng);
          y += 0.05 * U(rng);
          yaw += 0.05 * U(rng);
        }
        d->qpos[r.jx] = x; d->qpos[r.jy] = y; d->qpos[r.jyaw] = yaw;
        d->qvel[r.vx_adr] = d->qvel[r.vy_adr] = d->qvel[r.vyaw_adr] = 0.0;
        r.cmd = {0, 0, 0};
        r.vel = {0, 0, 0};
        r.cooldown = 0.0;
      }
      if (scripted) {
        set_ball(script_ball[0], script_ball[1], script_ball[2], script_ball[3], script_ball[4], script_ball[5]);
      } else {set_ball(0, 0, kBallR, 0, 0, 0);}
      mj_forward(m, d);
    };
  mj_resetData(m, d);
  if (scripted) {
    // parked robots must not overlap: spread them outside the boards
    for (int i = 0; i < n; ++i) {d->qpos[robots[i].jx] = 30.0 + 2.0 * i; d->qpos[robots[i].jy] = 30.0;}
  }
  reset_kickoff();

  Stats st;
  FILE * trace = trace_path.empty() ? nullptr : std::fopen(trace_path.c_str(), "w");
  FILE * events = events_path.empty() ? nullptr : std::fopen(events_path.c_str(), "w");
  if (trace) {
    std::fprintf(trace, "t,bx,by,bz,bqw,bqx,bqy,bqz,held");
    for (const auto & r : robots) {
      const char * tn = r.team ? "m" : "b";
      for (const char * f : {"x", "y", "yaw", "role", "act", "tx", "ty", "kick", "cvx", "cvy", "cwz"}) {
        std::fprintf(trace, ",%s%d_%s", tn, r.id, f);
      }
    }
    std::fprintf(trace, "\n");
  }
  auto ev = [&](double t, const char * kind, const std::string & extra) {
      if (!events) {return;}
      std::fprintf(events, "{\"t\":%.2f,\"ev\":\"%s\",\"bx\":%.2f,\"by\":%.2f%s%s}\n", t, kind,
        d->qpos[bq], d->qpos[bq + 1], extra.empty() ? "" : ",", extra.c_str());
    };
  auto who = [&](int i) {
      char b[96];
      std::snprintf(b, sizeof(b), "\"team\":%d,\"robot\":%d,\"ver\":\"%s\",\"x\":%.2f,\"y\":%.2f",
        robots[i].team, robots[i].id, vname(team_strat[robots[i].team]).c_str(), rx(i), ry(i));
      return std::string(b);
    };

  // referee schedule: (time, command, team the command is for)
  struct RefEv {double t; int cmd; int team;};
  std::vector<RefEv> ref;
  if (!scripted) {ref = {{0.0, kRefStop, -1}, {1.0, kRefKickoff, static_cast<int>(seed % 2)}, {5.0, kRefStart, -1}};}
  bool in_play = scripted;
  int pending_ref = 0, pending_team = -1;
  int restart_team = -1;          // team taking the current restart (kick-off included)
  bool restart_live = false;      // the restart taker has not kicked yet
  bool restart_touched = false;   // the restart taker has touched the ball
  int last_touch = -1;            // robot index
  int last_hold_team = -1;        // for steals
  int last_kick_robot = -1;       // an open pass / shot waiting for its outcome
  bool last_kick_shot = false;
  double last_kick_t = 0.0;
  double last_shot_dist = 0.0;
  int last_shot_team = -1;
  bool restart_pending = false;   // the ball is out, waiting for the restart placement
  double place_x = 0, place_y = 0;
  std::vector<Snapshot> history;
  size_t script_i = 0;
  double next_trace = 0.0;
  std::vector<double> last_contact(n * n, -1e9);   // contact onsets need 0.3 s apart

  const long total_steps = static_cast<long>(duration / dt);
  for (long step = 0; step <= total_steps; ++step) {
    const double t = step * dt;
    for (size_t k = 0; k < ref.size();) {
      if (ref[k].t <= t + 1e-9) {
        pending_ref = ref[k].cmd;
        pending_team = ref[k].team;
        if (ref[k].cmd == kRefStart) {in_play = true; restart_live = restart_team >= 0; restart_touched = false;}
        if (ref[k].cmd == kRefStop) {in_play = false;}
        if (ref[k].cmd != kRefStart && ref[k].cmd != kRefStop) {
          restart_team = ref[k].team;
          if (ref[k].cmd != kRefKickoff && restart_pending) {
            set_ball(place_x, place_y, kBallR, 0, 0, 0);
            restart_pending = false;
          }
        }
        char b[64];
        std::snprintf(b, sizeof(b), "\"cmd\":\"%s\",\"for\":%d", ref_name(ref[k].cmd), ref[k].team);
        ev(t, "referee", b);
        ref.erase(ref.begin() + static_cast<long>(k));
      } else {++k;}
    }

    // ---------------- behaviour cycle (30 Hz) ----------------
    if (step % steps_per_cycle == 0) {
      Snapshot now{};
      for (int i = 0; i < n; ++i) {
        const double c = std::cos(ryaw(i)), s = std::sin(ryaw(i));
        now.x[i] = rx(i); now.y[i] = ry(i);
        now.vx[i] = c * robots[i].vel[0] - s * robots[i].vel[1];
        now.vy[i] = s * robots[i].vel[0] + c * robots[i].vel[1];
      }
      now.bx = d->qpos[bq]; now.by = d->qpos[bq + 1];
      now.bvx = d->qvel[bv]; now.bvy = d->qvel[bv + 1];
      history.push_back(now);
      if (history.size() > 64) {history.erase(history.begin());}

      if (scripted) {
        while (script_i < script.size() && script[script_i].t <= t + 1e-9) {
          const auto & c = script[script_i++];
          if (c.robot < 0 || c.robot >= n) {continue;}
          Robot & r = robots[c.robot];
          r.cmd = {c.vx, c.vy, c.wz};
          r.rep.out.kick_power = c.kick;
          r.rep.out.kick_height = c.height;
        }
      } else {
        std::vector<Rep> prev(n);
        for (int i = 0; i < n; ++i) {prev[i] = robots[i].rep;}
        const double bz = d->qpos[bq + 2];
        for (int i = 0; i < n; ++i) {
          const Robot & r = robots[i];
          Req q{};
          const int hd = obs_delay + static_cast<int>(std::lround(human[r.team] * 6.0));
          const Snapshot & sn = history[history.size() - 1 - std::min<size_t>(hd, history.size() - 1)];
          q.now_ms = t * 1000.0;
          q.referee = pending_ref;
          q.referee_own = (pending_team == r.team) ? 1 : 0;
          q.x = rx(i) + noise_pos * N01(rng);
          q.y = ry(i) + noise_pos * N01(rng);
          q.yaw = ryaw(i) + 0.5 * noise_pos * N01(rng);
          q.vx = r.vel[0];
          q.vy = r.vel[1];
          q.wz = r.vel[2];
          const double bd = std::hypot(sn.bx - rx(i), sn.by - ry(i));
          const bool own_ball = r.held;
          q.ball_fresh = (bd <= kViewRange && (own_ball || U01(rng) >= ball_drop)) ? 1 : 0;
          const double bs = noise_ball * (0.2 + bd / 5.0) * (bz > 0.5 ? 2.0 : 1.0);
          q.bx = own_ball ? d->qpos[bq] : sn.bx + bs * N01(rng);
          q.by = own_ball ? d->qpos[bq + 1] : sn.by + bs * N01(rng);
          q.bvx = sn.bvx + 2.0 * bs * N01(rng);
          q.bvy = sn.bvy + 2.0 * bs * N01(rng);
          q.sensor = own_ball ? 0.05 : INFINITY;
          q.n_mates = 0;
          if (step > 0) {
            for (int j = 0; j < n; ++j) {
              if (robots[j].team == r.team) {q.mates[q.n_mates++] = prev[j].state;}
            }
          }
          q.n_obs = 0;
          for (int j = 0; j < n; ++j) {
            if (j == i) {continue;}
            if (std::hypot(sn.x[j] - rx(i), sn.y[j] - ry(i)) > kViewRange) {continue;}
            q.obs[q.n_obs][0] = sn.x[j] + noise_pos * N01(rng);
            q.obs[q.n_obs][1] = sn.y[j] + noise_pos * N01(rng);
            ++q.n_obs;
          }
          write_all(r.fd, &q, sizeof(q));
        }
        pending_ref = 0;
        for (int i = 0; i < n; ++i) {
          Robot & r = robots[i];
          Rep fresh;
          if (!read_all(r.fd, &fresh, sizeof(fresh))) {std::fprintf(stderr, "robot died\n"); return 1;}
          r.cmd_queue.push_back(fresh);
          const size_t lag = static_cast<size_t>(cmd_delay + std::lround(human[r.team] * 3.0));
          while (r.cmd_queue.size() > lag + 1) {r.cmd_queue.erase(r.cmd_queue.begin());}
          r.rep = r.cmd_queue.front();
          r.rep.state = fresh.state;
          r.cmd = {r.rep.out.vx, r.rep.out.vy, r.rep.out.vr};
          const double hu = human[r.team];
          if (hu > 0.0 && r.id != 1 && in_play) {
            if (t > r.wander_until && U01(rng) < 0.12 * hu / kBehaviourHz) {
              r.wander_until = t + 0.5 + 1.5 * U01(rng);
              const double a = U(rng) * M_PI, sp = 1.5 * U01(rng);
              r.wvx = sp * std::cos(a);
              r.wvy = sp * std::sin(a);
            }
            if (t < r.wander_until && !r.held) {
              const double c = std::cos(ryaw(i)), s2 = std::sin(ryaw(i));
              r.cmd[0] = c * r.wvx + s2 * r.wvy;
              r.cmd[1] = -s2 * r.wvx + c * r.wvy;
            }
          }
        }
      }

      // kicks (behavior_node recharge gate, then the ball must be held, as in isaac_5v5.py)
      bool kicked_this_cycle = false;
      for (int i = 0; i < n; ++i) {
        Robot & r = robots[i];
        if (r.rep.out.kick_power <= 0) {continue;}
        if (!scripted && t - r.last_kick_pub <= 3.0) {continue;}
        r.last_kick_pub = t;
        const int power = r.rep.out.kick_power;
        if (scripted) {r.rep.out.kick_power = 0;}
        if (!r.held || kicked_this_cycle) {
          ev(t, "kick_ignored", who(i));
          continue;
        }
        kicked_this_cycle = true;
        const double yaw = ryaw(i);
        const double h = std::max(1, r.rep.out.kick_height);
        const double loft = kMaxLoftDeg * M_PI / 180.0 * std::clamp(h - 1.0, 0.0, 7.0) / 7.0;
        const double e = (kick_err + 10.0 * human[r.team]) * M_PI / 180.0 * N01(rng);
        const double speed = kKickSpeedPerPower * kick_scale * power;
        const double c = std::cos(yaw), s = std::sin(yaw);
        const double ce = std::cos(yaw + e), se = std::sin(yaw + e);
        const double wvx = c * r.vel[0] - s * r.vel[1], wvy = s * r.vel[0] + c * r.vel[1];
        set_ball(rx(i) + (kHoldDist + 0.01) * c, ry(i) + (kHoldDist + 0.01) * s,
          std::max(kBallR, d->qpos[bq + 2]),
          wvx + speed * std::cos(loft) * ce, wvy + speed * std::cos(loft) * se, speed * std::sin(loft));
        r.cooldown = kKickCooldown;
        r.held = false;
        last_touch = i;
        if (restart_live && r.team == restart_team) {restart_live = false;}
        if (in_play) {
          st.kicks[r.team]++;
          if (loft > 0.0) {st.lofted[r.team]++;}
          const double gx = r.team == 0 ? L / 2.0 : -L / 2.0;
          bool shot = false;
          const double bvx0 = d->qvel[bv], bvy0 = d->qvel[bv + 1];
          if ((gx - d->qpos[bq]) * bvx0 > 0.0) {
            const double tt = (gx - d->qpos[bq]) / bvx0;
            shot = std::fabs(d->qpos[bq + 1] + bvy0 * tt) < GW / 2.0 + 0.5;
          }
          if (shot) {
            st.shots[r.team]++;
            last_shot_dist = std::hypot(gx - rx(i), ry(i));
            last_shot_team = r.team;
            st.shot_dist_sum[r.team] += last_shot_dist;
          } else {st.passes[r.team]++;}
          last_kick_robot = i;
          last_kick_shot = shot;
          last_kick_t = t;
          char b[160];
          std::snprintf(b, sizeof(b), ",\"power\":%d,\"height\":%d,\"shot\":%d", power, r.rep.out.kick_height,
            shot ? 1 : 0);
          ev(t, "kick", who(i) + b);
        }
      }
      if (trace && t + 1e-9 >= next_trace) {
        next_trace += trace_dt;
        int held_by = -1;
        for (int i = 0; i < n; ++i) {if (robots[i].held) {held_by = i;}}
        std::fprintf(trace, "%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%d", t, d->qpos[bq], d->qpos[bq + 1],
          d->qpos[bq + 2], d->qpos[bq + 3], d->qpos[bq + 4], d->qpos[bq + 5], d->qpos[bq + 6], held_by);
        for (int i = 0; i < n; ++i) {
          const auto & r = robots[i];
          std::fprintf(trace, ",%.3f,%.3f,%.3f,%d,%d,%.2f,%.2f,%d,%.2f,%.2f,%.2f", rx(i), ry(i), ryaw(i),
            r.rep.role, r.rep.action, r.rep.tx, r.rep.ty, r.rep.out.kick_power, r.cmd[0], r.cmd[1], r.cmd[2]);
        }
        std::fprintf(trace, "\n");
      }
    }

    // ---------------- robots: velocity set before the physics step ----------------
    for (int i = 0; i < n; ++i) {
      Robot & r = robots[i];
      for (int k = 0; k < 3; ++k) {
        const double lim = (k < 2 ? kMaxAcc : kMaxAlpha) * dt;
        r.vel[k] += std::clamp(r.cmd[k] - r.vel[k], -lim, lim);
      }
      const double c = std::cos(ryaw(i)), s = std::sin(ryaw(i));
      d->qvel[r.vx_adr] = c * r.vel[0] - s * r.vel[1];
      d->qvel[r.vy_adr] = s * r.vel[0] + c * r.vel[1];
      d->qvel[r.vyaw_adr] = r.vel[2];
    }

    // ---------------- ball holding (ball_hold.py) ----------------
    {
      const double bx = d->qpos[bq], by = d->qpos[bq + 1], bz = d->qpos[bq + 2];
      double * f = d->xfrc_applied + 6 * ball_body;
      for (int k = 0; k < 6; ++k) {f[k] = 0.0;}
      for (int i = 0; i < n; ++i) {
        Robot & r = robots[i];
        r.cooldown = std::max(0.0, r.cooldown - dt);
        const double yaw = ryaw(i), c = std::cos(yaw), s = std::sin(yaw);
        const double dx = bx - rx(i), dy = by - ry(i);
        const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
        const bool in_pocket = lx > kPocketX0 && lx < kPocketX1 && std::fabs(ly) < kPocketY && bz < kPocketZ;
        r.held = in_pocket && std::hypot(lx - kHoldDist, ly) < kHeldTol;
        if (!in_pocket || r.cooldown > 0.0) {continue;}
        const double hx = rx(i) + kHoldDist * c, hy = ry(i) + kHoldDist * s;
        const double wz = d->qvel[r.vyaw_adr];
        const double pvx = d->qvel[r.vx_adr] - wz * kHoldDist * s;
        const double pvy = d->qvel[r.vy_adr] + wz * kHoldDist * c;
        double fx = kHoldK * (hx - bx) + kHoldC * (pvx - d->qvel[bv]);
        double fy = kHoldK * (hy - by) + kHoldC * (pvy - d->qvel[bv + 1]);
        const double fm = std::hypot(fx, fy);
        if (fm > kHoldMaxF) {fx *= kHoldMaxF / fm; fy *= kHoldMaxF / fm;}
        f[0] += fx;
        f[1] += fy;
        // spin toward rolling with the hold point (free joint angular velocity is in the body
        // frame in MuJoCo; the ball's orientation is reset at every kick, so use world rates)
        double wbx = 0, wby = 0;
        {
          double wl[3] = {d->qvel[bv + 3], d->qvel[bv + 4], d->qvel[bv + 5]}, ww[3];
          mju_rotVecQuat(ww, wl, d->qpos + bq + 3);
          wbx = ww[0];
          wby = ww[1];
        }
        double tx = kSpinK * (-pvy / kBallR - wbx), ty = kSpinK * (pvx / kBallR - wby);
        const double tm = std::hypot(tx, ty);
        if (tm > kSpinMax) {tx *= kSpinMax / tm; ty *= kSpinMax / tm;}
        f[3] += tx;
        f[4] += ty;
      }
    }

    mj_step(m, d);
    // PhysX-style damping of the ball
    for (int k = 0; k < 3; ++k) {d->qvel[bv + k] *= 1.0 / (1.0 + kBallLinDamp * dt);}
    for (int k = 3; k < 6; ++k) {d->qvel[bv + k] *= 1.0 / (1.0 + kBallAngDamp * dt);}

    const double bx = d->qpos[bq], by = d->qpos[bq + 1], bz = d->qpos[bq + 2];
    st.max_ball_z = std::max(st.max_ball_z, bz);

    // ---------------- robot-robot contacts (statistics) ----------------
    if (in_play) {
      for (int k = 0; k < d->ncon; ++k) {
        const int b1 = m->geom_bodyid[d->contact[k].geom[0]], b2 = m->geom_bodyid[d->contact[k].geom[1]];
        const int i = body_owner[b1], j = body_owner[b2];
        if (i < 0 || j < 0 || i == j) {continue;}
        const int a = std::min(i, j), b = std::max(i, j);
        const bool onset = t - last_contact[a * n + b] > 0.3;
        last_contact[a * n + b] = t;
        if (onset) {
          st.contacts++;
          const double dx = rx(b) - rx(a), dy = ry(b) - ry(a), dd = std::max(1e-6, std::hypot(dx, dy));
          const double va = (d->qvel[robots[a].vx_adr] * dx + d->qvel[robots[a].vy_adr] * dy) / dd;
          const double vb = -(d->qvel[robots[b].vx_adr] * dx + d->qvel[robots[b].vy_adr] * dy) / dd;
          if (va + vb > 1.5) {st.hard[va >= vb ? robots[a].team : robots[b].team]++;}
        }
      }
    }

    // ---------------- touches, passes, possession ----------------
    int holder = -1;
    for (int i = 0; i < n; ++i) {
      Robot & r = robots[i];
      if (r.held) {holder = i;}
      const bool tch = std::hypot(bx - rx(i), by - ry(i)) < kTouch && bz < 0.4;
      if (tch && !r.touching) {
        const bool restart_touch = restart_live && r.team == restart_team;
        if (in_play || restart_live) {
          if (restart_touch) {st.restart_touches[r.team]++;}
          else if (in_play) {
            st.touches[r.team]++;
            if (last_touch >= 0 && robots[last_touch].team != r.team) {st.gains[r.team]++;}
            if (st.first_touch[r.team] < 0) {st.first_touch[r.team] = t;}
          }
          ev(t, restart_touch ? "touch_restart" : "touch", who(i));
        }
        // outcome of the last kick: the next robot to touch the ball after it left the kicker
        if (last_kick_robot >= 0 && in_play && (i != last_kick_robot || t - last_kick_t > 0.5)) {
          const int kt = robots[last_kick_robot].team;
          if (!last_kick_shot) {
            if (r.team == kt && i != last_kick_robot) {
              st.passes_ok[kt]++;
              const int c = ++st.chain_cur[kt];
              st.chain_max[kt] = std::max(st.chain_max[kt], c);
              if (c == 3) {st.chains3[kt]++;}
              ev(t, "pass_ok", who(i));
            } else if (r.team != kt) {
              st.passes_cut[kt]++;
              st.chain_cur[kt] = 0;
              ev(t, "pass_cut", who(i));
            } else {
              ev(t, "pass_self", who(i));
            }
          }
          last_kick_robot = -1;
        }
        if (in_play && r.team != (last_touch >= 0 ? robots[last_touch].team : r.team)) {
          st.chain_cur[1 - r.team] = 0;
        }
        if (restart_live && r.team != restart_team) {
          restart_live = false;
          if (in_play && !restart_touched) {st.restart_fouls[r.team]++; ev(t, "restart_foul", who(i));}
        }
        if (restart_live && r.team == restart_team) {restart_touched = true;}
      }
      r.touching = tch;
      if (tch) {last_touch = i;}
    }
    if (!in_play) {last_hold_team = -1;}
    if (in_play) {
      st.play_time += dt;
      st.ball_x_sum += bx * dt;
      if (holder >= 0) {
        st.possession[robots[holder].team] += dt;
        const int ht = robots[holder].team;
        if (last_hold_team >= 0 && last_hold_team != ht) {st.steals[ht]++;}
        last_hold_team = ht;
      }
      if (last_touch >= 0) {st.control[robots[last_touch].team] += dt;}
    }

    if (scripted) {continue;}

    // ---------------- goal / out ----------------
    const bool any_held = holder >= 0;
    if (std::fabs(bx) > L / 2.0 + kBallR && std::fabs(by) < GW / 2.0 && bz < 1.0 && !any_held) {
      const int scorer = bx > 0 ? 0 : 1;   // blue attacks +x
      if (in_play) {
        st.goals[scorer]++;
        char b[96];
        std::snprintf(b, sizeof(b), "\"scorer\":%d,\"shot_dist\":%.2f,\"score\":[%d,%d]", scorer,
          last_shot_team == scorer ? last_shot_dist : -1.0, st.goals[0], st.goals[1]);
        ev(t, "goal", b);
      }
      st.chain_cur[0] = st.chain_cur[1] = 0;
      last_shot_team = -1;
      last_kick_robot = -1;
      reset_kickoff();
      in_play = false;
      restart_live = false;
      ref.clear();
      ref.push_back({t, kRefStop, -1});
      ref.push_back({t + 2.0, kRefKickoff, 1 - scorer});
      ref.push_back({t + 6.0, kRefStart, -1});
    } else if (isaac_out) {
      if (std::fabs(bx) > L / 2.0 + 1.0 || std::fabs(by) > W / 2.0 + 1.0) {set_ball(0, 0, kBallR, 0, 0, 0);}
    } else if (in_play && !any_held &&
      (std::fabs(bx) > L / 2.0 + kBallR || std::fabs(by) > W / 2.0 + kBallR))
    {
      const int lt = last_touch >= 0 ? robots[last_touch].team : 0;
      const int to = 1 - lt;
      int cmd;
      if (std::fabs(by) > W / 2.0 + kBallR && std::fabs(bx) <= L / 2.0 + kBallR) {
        cmd = kRefThrowin;
        place_x = std::clamp(bx, -L / 2.0 + 0.5, L / 2.0 - 0.5);
        place_y = (by > 0 ? 1 : -1) * (W / 2.0 - 0.25);
      } else {
        const int defender = bx > 0 ? 1 : 0;    // blue defends -x
        const double sx = bx > 0 ? 1.0 : -1.0, sy = by > 0 ? 1.0 : -1.0;
        if (lt == defender) {
          cmd = kRefCorner;
          place_x = sx * (L / 2.0 - 0.25);
          place_y = sy * (W / 2.0 - 0.25);
        } else {
          cmd = kRefGoalkick;
          place_x = sx * (L / 2.0 - 1.0);
          place_y = sy * 1.5;
        }
      }
      st.outs[lt]++;
      st.restarts[to]++;
      if (last_kick_robot >= 0 && !last_kick_shot) {st.passes_out[robots[last_kick_robot].team]++;}
      last_kick_robot = -1;
      st.chain_cur[0] = st.chain_cur[1] = 0;
      char b[96];
      std::snprintf(b, sizeof(b), "\"last_team\":%d,\"restart\":\"%s\",\"for\":%d", lt, ref_name(cmd), to);
      ev(t, "out", b);
      in_play = false;
      restart_live = false;
      restart_pending = true;
      // park the ball outside while robots stop; it is placed when the restart is called
      set_ball(std::clamp(bx, -L / 2.0 - 1.2, L / 2.0 + 1.2), std::clamp(by, -W / 2.0 - 1.2, W / 2.0 + 1.2),
        kBallR, 0, 0, 0);
      ref.clear();
      ref.push_back({t, kRefStop, -1});
      ref.push_back({t + 1.0, cmd, to});
      ref.push_back({t + 6.0, kRefStart, -1});
    }
  }

  for (auto & r : robots) {if (r.fd >= 0) {::close(r.fd);}}
  for (auto & r : robots) {if (r.pid > 0) {waitpid(r.pid, nullptr, 0);}}
  if (trace) {std::fclose(trace);}
  if (events) {std::fclose(events);}
  mj_deleteData(d);
  mj_deleteModel(m);

  const double pt = std::max(1e-9, st.play_time);
  std::printf(
    "{\"sim\":\"mujoco3d\",\"blue\":\"%s\",\"magenta\":\"%s\",\"seed\":%u,\"duration\":%.0f,"
    "\"goals\":[%d,%d],\"shots\":[%d,%d],\"kicks\":[%d,%d],\"lofted\":[%d,%d],\"passes\":[%d,%d],"
    "\"passes_ok\":[%d,%d],\"passes_cut\":[%d,%d],\"passes_out\":[%d,%d],"
    "\"possession\":[%.3f,%.3f],\"control\":[%.3f,%.3f],"
    "\"touches\":[%d,%d],\"gains\":[%d,%d],\"restart_fouls\":[%d,%d],\"restart_touches\":[%d,%d],\"first_touch\":[%.1f,%.1f],"
    "\"ball_x_mean\":%.3f,\"play_time\":%.1f,\"contacts\":%d,\"hard\":[%d,%d],"
    "\"chain_max\":[%d,%d],\"chains3\":[%d,%d],\"shot_dist\":[%.2f,%.2f],"
    "\"outs\":[%d,%d],\"restarts\":[%d,%d],\"steals\":[%d,%d],\"max_ball_z\":%.2f}\n",
    blue.c_str(), magenta.c_str(), seed, duration, st.goals[0], st.goals[1], st.shots[0], st.shots[1],
    st.kicks[0], st.kicks[1], st.lofted[0], st.lofted[1], st.passes[0], st.passes[1], st.passes_ok[0],
    st.passes_ok[1], st.passes_cut[0], st.passes_cut[1], st.passes_out[0], st.passes_out[1],
    st.possession[0] / pt, st.possession[1] / pt, st.control[0] / pt, st.control[1] / pt,
    st.touches[0], st.touches[1], st.gains[0], st.gains[1], st.restart_fouls[0], st.restart_fouls[1], st.restart_touches[0], st.restart_touches[1],
    st.first_touch[0], st.first_touch[1], st.ball_x_sum / pt, st.play_time, st.contacts, st.hard[0],
    st.hard[1], st.chain_max[0], st.chain_max[1], st.chains3[0], st.chains3[1],
    st.shot_dist_sum[0] / std::max(1, st.shots[0]), st.shot_dist_sum[1] / std::max(1, st.shots[1]),
    st.outs[0], st.outs[1], st.restarts[0], st.restarts[1], st.steals[0], st.steals[1], st.max_ball_z);
  return 0;
}
