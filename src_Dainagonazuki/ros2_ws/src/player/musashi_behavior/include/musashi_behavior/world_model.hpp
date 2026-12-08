// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// WorldModel: the per-cycle snapshot the behavior logic reads and writes.
//
// It keeps the member names of the legacy `Data` class (data/data.h) so that
// the ported strategy code under src/core/ stays line-for-line comparable
// with the original. Unlike the legacy blackboard it holds no threads, ini
// files or hardware handles: behavior_node fills it from ROS topics before
// each cycle and turns the outputs (hardware.*) into ROS messages after it.
// Everything is in the team frame (+x towards the opponent goal).
#pragma once

#include <cmath>

#include "musashi_behavior/legacy_compat.hpp"

namespace musashi_behavior
{

const int MAX_ROBOT_NUM = 6;
const int MAX_OBSTACLE_NUM = 8;
const int MAX_WHOLE_OBSTACLE_NUM = 8;

class Vector : public MuVector
{
public:
  Vector() = default;
  Vector(double x_, double y_, double z_ = 0.0)
  : MuVector(x_, y_), z(z_), norm(muNorm(MuVector(x_, y_))), theta(muTheta(MuVector(x_, y_))) {}
  double z{0.0};
  double norm{0.0};
  double theta{0.0};
};

class Position : public MuPoint
{
public:
  Position() = default;
  Position(double x_, double y_, double angle_ = 0.0) : MuPoint(x_, y_), angle(angle_) {}
  double z{0.0};
  double angle{0.0};
  double confidence{0.0};
  double conf_log{0.0};
};

class Polar : public MuPolar
{
public:
  Polar() : MuPolar(-1.0, 0.0) {}
  Polar(double d, double a) : MuPolar(d, a) {}
};

class Object : public Polar
{
public:
  Position position;
  Vector speed;
  Polar raw;
  double time{0.0};
};

class Obstacle : public Object
{
public:
  int teammate{0};
  int label{0};
  int fromTM{0};
  double width{0.0};
};

namespace State
{
const int Init = 0;
namespace InPlay
{
const int NotReady = 1;
const int Ready = 2;
const int ReStart = 3;
const int TimeOver = 4;
const int SetReceive = 9;
const int PassFinish = 10;
}  // namespace InPlay
namespace SetPlay
{
const int NotReady = 5;
const int Ready = 6;
const int ReStart = 7;
const int TimeOver = 8;
}  // namespace SetPlay
}  // namespace State

namespace Role
{
const int Init = 0;
const int Alpha = 1;
const int Beta = 2;
const int Gamma = 3;
const int Delta = 4;
const int Goalie = 5;
}  // namespace Role

namespace Action
{
const int Stop = 0;
const int Start = 1;
const int InPlay = 2;
namespace Position
{
const int MyKickOff = 3;
const int MyFreeKick = 4;
const int MyThrowIn = 5;
const int MyGoalKick = 6;
const int MyCornerKick = 7;
const int MyPenaltyKick = 8;
const int OppKickOff = 9;
const int OppFreeKick = 10;
const int OppThrowIn = 11;
const int OppGoalKick = 12;
const int OppCornerKick = 13;
const int OppPenaltyKick = 14;
const int Position1 = 42;
const int Position2 = 43;
const int Position3 = 44;
const int Position4 = 45;
const int PassPractice = 46;
const int Demo = 47;
const int GameFuroOffence = 50;
const int GameFuroDefence = 51;
}  // namespace Position
namespace Run
{
const int MyKickOff = 15;
const int MyFreeKick = 16;
const int MyThrowIn = 17;
const int MyGoalKick = 18;
const int MyCornerKick = 19;
const int MyPenaltyKick = 20;
const int OppKickOff = 21;
const int OppFreeKick = 22;
const int OppThrowIn = 23;
const int OppGoalKick = 24;
const int OppCornerKick = 25;
const int OppPenaltyKick = 26;
const int PassPractice = 48;
const int Demo = 49;
const int GameFuroOffence = 52;
const int GameFuroDefence = 53;
}  // namespace Run
const int DropBall = 27;
const int MyGoal = 28;
const int OppGoal = 29;
const int Parking = 30;
namespace Remote
{
const int Go = 31;
const int Back = 32;
const int Left = 33;
const int Right = 34;
const int TurnLeft = 35;
const int TurnRight = 36;
const int GoTo = 37;
}  // namespace Remote
const int CalibCompass = 38;
const int CalibDistance = 39;
const int CalibBall = 40;
const int CalibBallDistance = 41;
}  // namespace Action

// Debug state codes written to data.O_state (data.h).
namespace OffenceState
{
	const int inplay_My                             = 1;
	const int inplay_Nonill                         = 2;
	const int inplay_Ill_Att                        = 3;
	const int inplay_Ill_Def                        = 4;
	const int inplay_Ill_Fie                        = 5;
	const int inplay_O_D                            = 6;
	const int inplay_Alpha                          = 7;
	const int inplay_Beta                           = 8;
	const int inplay_Gamma                          = 9;
	const int inplay_Delta                          = 10;
	const int offence_Beta                          = 11;
	const int offence_Restart                       = 12;
	const int offence_Pass                          = 13;
	const int offence_DropBall                      = 14;
	const int offence_NonBall                       = 15;
	const int offence_HaveBall                      = 16;
	const int offence_NonHaveBall                   = 17;
	const int move_moveto                           = 18;
	const int dribble_turn                          = 19;
	const int dribble_gotogoal                      = 20;
	const int dribble_case1                         = 21;
	const int dribble_case2                         = 22;
	const int dribble_case3                         = 23;
	const int dribble_case4                         = 24;
	const int dribble_case5                         = 25;
	const int dribble_default                       = 26;
	const int dribble_height1                       = 27;
	const int dribble_height2                       = 28;
	const int dribble_height3                       = 29;
	const int dribble_height4                       = 30;
	const int dribble_height5                       = 31;
	const int dribble_height6                       = 32;
	const int dribble_height7                       = 33;
	const int dribble_shootcount                    = 34;
	const int dribble_shoot                         = 35;
	const int ballget_BallGet                       = 36;
	const int defence_case0                         = 37;
	const int defence_case1                         = 38;
	const int defence_case2                         = 39;
	const int defence_case3                         = 40;
	const int defence_challenge_cover_NonMyarea_Opp = 41;
	const int defence_challenge_cover_Myarea_Opp    = 42;
	const int defence_func_gotoDFHomePos            = 43;
	const int defence_challenge                     = 44;
	const int defence_cover_defence                 = 45;
	const int support_defence                       = 46;
	const int support_NonBall                       = 47;
	const int support_Ball                          = 48;
	const int support_cover_for_Pass                = 49;
	const int support_NearBall                      = 50;
	const int support_BallGet                       = 51;
	const int support_FarBall                       = 52;
	const int move_moveto_forballget                = 53;
	const int inplay_Opp                            = 54;
	const int A                            = 55;
	const int B = 56;
	const int C = 57;
	const int D = 58;
	const int E = 59;
	const int F = 60;
}  // namespace OffenceState

class Teammate : public Object
{
public:
  Teammate()
  {
    for (int & o : orders) {o = Role::Init;}
  }
  int available{0};
  int id{0};
  int action{Action::Stop};
  int state{State::Init};
  int role{Role::Init};
  int orders[MAX_ROBOT_NUM];
  int formation{0};
  int haveBall{0};
  int pass_state{0};
  Object ball;
  Object center;
  Object goal;
  Object myGoal;
  Obstacle obstacles[MAX_OBSTACLE_NUM];
};

class Opponent : public Obstacle
{
public:
  int label{0};
  int priority{0};
  int haveball{0};
  Position shootblock;
  Position second_position;
};

struct LineParameter
{
  double a{0.0};
  double b{0.0};
  double c{0.0};
};

struct Odometry
{
  double velocity{0.0};
  double angle{0.0};
  double omega{0.0};
  double rpm[3]{0.0, 0.0, 0.0};
};

// Outputs of one behavior cycle (legacy HardwareData, trimmed to what the
// strategy code touches). behavior_node maps them to ROS topics:
//   motors.command / com.motor -> cmd_vel (robot frame: x forward, y left)
//   kicker.power + variablekicker.height -> kick [power, height]
//   finger -> finger/command
struct HardwareData
{
  struct Velocities
  {
    double vx{0.0};
    double vy{0.0};
    double vr{0.0};
  };
  struct Motors
  {
    int enable{1};
    Velocities command, real, cn, test;
  } motors;
  struct Com
  {
    Velocities motor;
  } com;
  struct Kicker
  {
    int power{0};
    int option{0};
  } kicker;
  struct VariableKicker
  {
    int height{0};
    int result{0};
  } variablekicker;
  int servo{0};
  int servo_switch{0};
  double compass{0.0};
  double gyro{0.0};
  int finger{0};
  int arm{0};
  int sensored_ball_distance{0};
};

class Attacker
{
public:
  int situation{0};
  int attacker_state{0};
  double probability{0.0};
  double distance{0.0};
  double angle{0.0};
  Position positon;  // (sic) legacy spelling kept
  int shoot_line_available{0};
  int kick_flag{0};
  int pass_target_role{0};
  int pass_received{0};
  int dribble_range_flag{0};
};

class WorldModel
{
public:
  WorldModel()
  {
    for (int & o : orders) {o = Role::Init;}
    reset_field_points();
  }

  // Recompute goal/centre after the field size changed.
  void reset_field_points()
  {
    center.position.x = 0.0;
    center.position.y = 0.0;
    goal.position.x = FIELD_HEIGHT / 2.0;
    goal.position.y = 0.0;
    myGoal.position.x = -FIELD_HEIGHT / 2.0;
    myGoal.position.y = 0.0;
  }

  int id{1};
  int debug{0};
  int color{0};
  int ball_color{0};
  int half{0};
  int action{Action::Stop};
  int state{State::Init};
  int role{Role::Init};
  int lastAction{Action::Stop};
  int lastState{State::Init};
  int lastRole{Role::Init};
  int O_state{State::Init};
  int ballget{0};
  int pass_state{0};
  int choice_area{0};
  int orders[MAX_ROBOT_NUM];
  Position position;
  Vector speed;
  Position moveto_position;
  Object ball;
  Object goal;
  Object myGoal;
  Object center;
  Polar greenMoment;
  Position haveball_position;
  Object passdeg;
  Obstacle obstacles[MAX_WHOLE_OBSTACLE_NUM];
  Teammate teammates[MAX_ROBOT_NUM];
  Odometry odometry;
  HardwareData hardware;
  Attacker attacker;
  double enemy_x{0.0};
  double enemy_y{0.0};
  double pass_loc_x{0.0};
  double pass_loc_y{0.0};
  double pass_loc_beta_x{0.0};
  double pass_loc_beta_y{0.0};
  double pass_loc_gamma_x{0.0};
  double pass_loc_gamma_y{0.0};
  int formation{0};
  int haveBall{0};
  int team_haveball_role{0};
  int team_haveball_id{0};
  int team_nearestball_role{0};
  int team_nearestball_id{0};
  int team_nearestball2nd_role{0};
  int team_nearestball2nd_id{0};
  double loopTime{33.3};   // [ms] cycle period
  double SRloopTime{0.0};  // [ms] period used for the acceleration limit
};

// The ported code is written against the legacy name.
using Data = WorldModel;

}  // namespace musashi_behavior
