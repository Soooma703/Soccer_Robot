// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
//
// behavior_node: ROS 2 front end of the ported strategy (src/core).
// Each cycle: ROS inputs -> WorldModel (team frame) -> Behavior::main() ->
// cmd_vel / kick / finger/command / team/state.
#include "musashi_behavior/behavior_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>

#include <rclcpp/create_timer.hpp>

#include "core/behavior.h"
#include "musashi_behavior/referee.hpp"

namespace musashi_behavior
{

namespace mg = musashi_geometry;

namespace
{
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

geometry_msgs::msg::Quaternion quat_from_yaw(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

void set_relative(Object & o, const Position & me)
{
  o.distance = muDistance(me, o.position);
  o.angle = muAngle(me, o.position, me.angle);
}
}  // namespace

BehaviorNode::BehaviorNode(const rclcpp::NodeOptions & options)
: Node("behavior_node", options)
{
  robot_id_ = declare_parameter<int>("robot_id", 2);
  goalie_id_ = declare_parameter<int>("goalie_id", 1);
  team_ = declare_parameter<std::string>("team", "blue");
  team_aliases_ = declare_parameter<std::vector<std::string>>(
    "team_aliases", std::vector<std::string>{});
  const int team_color = declare_parameter<int>("team_color", 0);  // 0 cyan, 1 magenta
  attack_direction_ = declare_parameter<int>("attack_direction", 1);
  const double rate = declare_parameter<double>("loop_rate_hz", 30.0);
  teammate_timeout_s_ = declare_parameter<double>("teammate_timeout_s", 1.0);
  ball_timeout_s_ = declare_parameter<double>("ball_timeout_s", 0.5);
  fixed_role() = static_cast<int>(declare_parameter<int>("fixed_role", 1));
  behavior_printf_enabled() = declare_parameter<bool>("debug_print", false);

  // Field: a preset, optionally overridden key by key (config/field_*.yaml).
  field_ = mg::field_preset(declare_parameter<std::string>("field.preset", "msl"));
  field_.line_width = declare_parameter<double>("field.line_width", field_.line_width);
  field_.length = declare_parameter<double>("field.length", field_.length);
  field_.width = declare_parameter<double>("field.width", field_.width);
  field_.goal_width = declare_parameter<double>("field.goal_width", field_.goal_width);
  field_.goal_depth = declare_parameter<double>("field.goal_depth", field_.goal_depth);
  field_.goal_area_width = declare_parameter<double>("field.goal_area_width", field_.goal_area_width);
  field_.goal_area_depth = declare_parameter<double>("field.goal_area_depth", field_.goal_area_depth);
  field_.penalty_area_width =
    declare_parameter<double>("field.penalty_area_width", field_.penalty_area_width);
  field_.penalty_area_depth =
    declare_parameter<double>("field.penalty_area_depth", field_.penalty_area_depth);
  field_.center_radius = declare_parameter<double>("field.center_radius", field_.center_radius);
  field_.corner_radius = declare_parameter<double>("field.corner_radius", field_.corner_radius);
  set_field(field_);

  // Legacy timers read muGetTickCount(); give them the (sim) ROS clock.
  tick_source() = [this]() {return static_cast<double>(now().nanoseconds()) * 1e-6;};

  data_ = WorldModel();
  data_.reset_field_points();
  data_.id = robot_id_;
  data_.color = team_color;
  data_.loopTime = 1000.0 / rate;
  data_.SRloopTime = data_.loopTime;
  if (robot_id_ == goalie_id_) {data_.role = Role::Goalie;}

  behavior_ = std::make_unique<Behavior>();
  behavior_->set_have_ball(
    declare_parameter<double>("have_ball_distance", 0.43),
    declare_parameter<double>("have_ball_angle_deg", 20.0) * DEG_TO_RAD);
  behavior_->initialize(data_);

  // Half time: flip attack_direction without restarting.
  param_cb_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      for (const auto & p : params) {
        if (p.get_name() == "attack_direction") {attack_direction_ = p.as_int() >= 0 ? 1 : -1;}
        if (p.get_name() == "debug_print") {behavior_printf_enabled() = p.as_bool();}
        if (p.get_name() == "fixed_role") {fixed_role() = static_cast<int>(p.as_int());}
      }
      rcl_interfaces::msg::SetParametersResult r;
      r.successful = true;
      return r;
    });

  const auto sensor_qos = rclcpp::SensorDataQoS();
  pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "localization/pose", rclcpp::QoS(10),
    [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {pose_ = m;});
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "odom", sensor_qos, [this](nav_msgs::msg::Odometry::SharedPtr m) {odom_ = m;});
  ball_sub_ = create_subscription<musashi_player_msgs::msg::Object2D>(
    "vision/ball", sensor_qos, [this](musashi_player_msgs::msg::Object2D::SharedPtr m) {
      ball_ = m;
      ball_stamp_ = now();
    });
  obstacles_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
    "vision/obstacles", sensor_qos,
    [this](geometry_msgs::msg::PoseArray::SharedPtr m) {obstacles_ = m;});
  ball_sensor_sub_ = create_subscription<sensor_msgs::msg::Range>(
    "ball_sensor", sensor_qos, [this](sensor_msgs::msg::Range::SharedPtr m) {ball_sensor_ = m;});
  mates_sub_ = create_subscription<musashi_msgs::msg::PlayerStates>(
    "team/mates", rclcpp::QoS(10), [this](musashi_msgs::msg::PlayerStates::SharedPtr m) {
      mates_ = m;
      mates_stamp_ = now();
    });
  // The referee topic is per team: /<team>/referee. "../../referee" would also
  // work, but an explicit name is clearer in launch files and rqt.
  const std::string referee_topic =
    declare_parameter<std::string>("referee_topic", "/" + team_ + "/referee");
  referee_sub_ = create_subscription<musashi_msgs::msg::RefereeCmd>(
    referee_topic, rclcpp::QoS(10).reliable(),
    [this](musashi_msgs::msg::RefereeCmd::SharedPtr m) {
      const std::string target = upper(m->target_team);
      bool own = target == upper(team_);
      for (const auto & a : team_aliases_) {own = own || target == upper(a);}
      const auto action = referee_to_action(m->command, own);
      if (!action) {return;}
      if (*action != Action::Start && *action != data_.action) {data_.state = State::Init;}
      data_.action = *action;
      RCLCPP_INFO(get_logger(), "referee %s (%s) -> action %d",
        m->command.c_str(), own ? "own" : "opp", data_.action);
    });

  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  kick_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("kick", 10);
  finger_pub_ = create_publisher<std_msgs::msg::Int8>("finger/command", 10);
  state_pub_ = create_publisher<musashi_msgs::msg::PlayerState>("team/state", 10);

  last_kick_ = now();
  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate), [this]() {on_timer();});

  RCLCPP_INFO(get_logger(), "behavior_node: robot %d of team %s, field %.1fx%.1f, fixed_role %d",
    robot_id_, team_.c_str(), field_.length, field_.width, fixed_role());
}

BehaviorNode::~BehaviorNode() = default;

void BehaviorNode::fill_world()
{
  WorldModel & d = data_;
  const double now_ms = muGetTickCount();
  const int dir = attack_direction_;

  // --- self ---
  if (pose_) {
    const auto & p = pose_->pose.pose;
    const mg::Pose2D t = mg::map_to_team(
      mg::Pose2D{p.position.x, p.position.y, yaw_of(p.orientation)}, dir);
    d.position.x = t.x;
    d.position.y = t.y;
    d.position.angle = t.angle;
    d.position.confidence = 1.0;
  }
  if (odom_) {
    const auto & tw = odom_->twist.twist;  // child frame (base_link)
    d.hardware.motors.real.vx = tw.linear.x;
    d.hardware.motors.real.vy = tw.linear.y;
    d.hardware.motors.real.vr = tw.angular.z;
    const mg::Vec2 v = mg::rotate({tw.linear.x, tw.linear.y}, d.position.angle);
    d.speed = Vector(v.x, v.y);
    d.odometry.velocity = d.speed.norm;
    d.odometry.omega = tw.angular.z;
  }

  // --- fixed points ---
  set_relative(d.goal, d.position);
  set_relative(d.myGoal, d.position);
  set_relative(d.center, d.position);

  // --- ball ---
  const bool ball_fresh = ball_ && ball_->confidence > 0.0 &&
    (now() - ball_stamp_).seconds() < ball_timeout_s_;
  if (ball_fresh) {
    const mg::Vec2 bp = mg::map_to_team(
      mg::Vec2{ball_->position.position.x, ball_->position.position.y}, dir);
    const mg::Vec2 bv = mg::map_to_team(
      mg::Vec2{ball_->velocity.linear.x, ball_->velocity.linear.y}, dir);
    d.ball.position.x = bp.x;
    d.ball.position.y = bp.y;
    d.ball.speed = Vector(bv.x, bv.y);
    set_relative(d.ball, d.position);
    d.ball.raw = Polar(d.ball.distance, d.ball.angle);
    d.ball.time = now_ms;
  } else {
    d.ball.distance = -1.0;
    d.ball.raw = Polar();
    d.ball.speed = Vector();
  }

  // --- ball sensor (legacy unit: raw distance, < 150 = ball in the mouth) ---
  if (ball_sensor_) {
    const float r = ball_sensor_->range;
    d.hardware.sensored_ball_distance =
      (std::isfinite(r) && r <= ball_sensor_->max_range) ? static_cast<int>(r * 1000.0f) : 1000;
  } else {
    d.hardware.sensored_ball_distance = 0;  // no sensor: vision alone decides
  }

  // --- teammates (others only, indexed by id - 1) ---
  for (auto & t : d.teammates) {t = Teammate();}
  if (mates_ && (now() - mates_stamp_).seconds() < teammate_timeout_s_) {
    for (const auto & s : mates_->players) {
      if (s.id < 1 || s.id > MAX_ROBOT_NUM || s.id == robot_id_) {continue;}
      Teammate & t = d.teammates[s.id - 1];
      t.available = 1;
      t.id = s.id;
      t.action = s.action;
      t.state = s.state;
      t.role = s.role;
      t.haveBall = s.haveball;
      for (size_t k = 0; k < s.orders.size() && k < static_cast<size_t>(MAX_ROBOT_NUM); ++k) {
        t.orders[k] = s.orders[k];
      }
      const mg::Pose2D tp = mg::map_to_team(
        mg::Pose2D{s.position.position.x, s.position.position.y, yaw_of(s.position.orientation)},
        dir);
      t.position = Position(tp.x, tp.y, tp.angle);
      set_relative(t, d.position);
      t.ball.distance = s.ball.distance;
      t.ball.angle = s.ball.angle;
      t.ball.raw = Polar(s.ball.distance, s.ball.angle);
      if (s.ball.distance >= 0.0) {
        const mg::Vec2 bw = mg::from_relative_polar(tp, mg::Polar{s.ball.distance, s.ball.angle});
        t.ball.position = Position(bw.x, bw.y);
      }
      t.time = now_ms;
    }
  }

  // --- obstacles: nearest first, flag the ones that are teammates ---
  for (auto & o : d.obstacles) {o = Obstacle();}
  if (obstacles_) {
    std::vector<Obstacle> list;
    for (const auto & p : obstacles_->poses) {
      const mg::Vec2 op = mg::map_to_team(mg::Vec2{p.position.x, p.position.y}, dir);
      Obstacle o;
      o.position = Position(op.x, op.y);
      set_relative(o, d.position);
      o.raw = Polar(o.distance, o.angle);
      o.time = now_ms;
      for (const auto & t : d.teammates) {
        if (t.available && muDistance(t.position, o.position) < 0.5) {o.teammate = 1;}
      }
      list.push_back(o);
    }
    std::sort(list.begin(), list.end(),
      [](const Obstacle & a, const Obstacle & b) {return a.distance < b.distance;});
    for (size_t i = 0; i < list.size() && i < static_cast<size_t>(MAX_WHOLE_OBSTACLE_NUM); ++i) {
      d.obstacles[i] = list[i];
    }
  }
}

void BehaviorNode::on_timer()
{
  if (!pose_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for localization/pose");
    return;
  }
  fill_world();
  behavior_->main(data_);
  publish_outputs();
}

void BehaviorNode::publish_outputs()
{
  const HardwareData & hw = data_.hardware;

  geometry_msgs::msg::Twist tw;
  tw.linear.x = hw.com.motor.vx;
  tw.linear.y = hw.com.motor.vy;
  tw.angular.z = hw.com.motor.vr;
  cmd_vel_pub_->publish(tw);

  // The kicker board ignored triggers during its recharge time.
  if (hw.kicker.power > 0 && (now() - last_kick_).seconds() * 1000.0 > KICKER_WAIT_TIME) {
    std_msgs::msg::Float32MultiArray k;
    k.data = {static_cast<float>(hw.kicker.power), static_cast<float>(hw.variablekicker.height)};
    kick_pub_->publish(k);
    last_kick_ = now();
  }

  if (hw.finger != last_finger_) {
    std_msgs::msg::Int8 f;
    f.data = static_cast<int8_t>(hw.finger);
    finger_pub_->publish(f);
    last_finger_ = hw.finger;
  }

  musashi_msgs::msg::PlayerState s;
  s.header.stamp = now();
  s.header.frame_id = "map";
  s.color = data_.color;
  s.id = data_.id;
  s.action = data_.action;
  s.state = data_.state;
  s.role = data_.role;
  s.haveball = data_.haveBall;
  s.orders.assign(std::begin(data_.orders), std::end(data_.orders));
  s.ball.distance = static_cast<float>(data_.ball.distance);
  s.ball.angle = static_cast<float>(data_.ball.angle);
  s.goal.distance = static_cast<float>(data_.goal.distance);
  s.goal.angle = static_cast<float>(data_.goal.angle);
  s.my_goal.distance = static_cast<float>(data_.myGoal.distance);
  s.my_goal.angle = static_cast<float>(data_.myGoal.angle);
  const mg::Pose2D me = mg::team_to_map(
    mg::Pose2D{data_.position.x, data_.position.y, data_.position.angle}, attack_direction_);
  s.position.position.x = me.x;
  s.position.position.y = me.y;
  s.position.orientation = quat_from_yaw(me.angle);
  const mg::Pose2D mv = mg::team_to_map(
    mg::Pose2D{data_.moveto_position.x, data_.moveto_position.y, data_.moveto_position.angle},
    attack_direction_);
  s.moveto.position.x = mv.x;
  s.moveto.position.y = mv.y;
  s.moveto.orientation = quat_from_yaw(mv.angle);
  s.obstacle.distance = static_cast<float>(data_.obstacles[0].distance);
  s.obstacle.angle = static_cast<float>(data_.obstacles[0].angle);
  state_pub_->publish(s);
}

}  // namespace musashi_behavior

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<musashi_behavior::BehaviorNode>());
  rclcpp::shutdown();
  return 0;
}
