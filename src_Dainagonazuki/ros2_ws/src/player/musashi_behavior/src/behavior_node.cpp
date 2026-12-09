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
#include "musashi_behavior/world_io.hpp"

namespace musashi_behavior
{

namespace mg = musashi_geometry;

namespace
{
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

int parse_strategy(const std::string & s)
{
  return (s == "v2" || s == "2") ? 2 : 1;
}

geometry_msgs::msg::Quaternion quat_from_yaw(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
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
  // "v1" = legacy behaviour (Ver1), "v2" = Ver2 tactics in play.
  strategy_version() = parse_strategy(declare_parameter<std::string>("strategy", "v1"));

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
        if (p.get_name() == "strategy") {strategy_version() = parse_strategy(p.as_string());}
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

  RCLCPP_INFO(get_logger(),
    "behavior_node: robot %d of team %s, field %.1fx%.1f, fixed_role %d, strategy v%d",
    robot_id_, team_.c_str(), field_.length, field_.width, fixed_role(), strategy_version());
}

BehaviorNode::~BehaviorNode() = default;

void BehaviorNode::fill_world()
{
  RobotInputs in;
  if (pose_) {
    const auto & p = pose_->pose.pose;
    in.have_pose = true;
    in.x = p.position.x;
    in.y = p.position.y;
    in.yaw = yaw_of(p.orientation);
  }
  if (odom_) {
    const auto & tw = odom_->twist.twist;  // child frame (base_link)
    in.have_odom = true;
    in.vx = tw.linear.x;
    in.vy = tw.linear.y;
    in.wz = tw.angular.z;
  }
  in.ball_fresh = ball_ && ball_->confidence > 0.0 &&
    (now() - ball_stamp_).seconds() < ball_timeout_s_;
  if (in.ball_fresh) {
    in.bx = ball_->position.position.x;
    in.by = ball_->position.position.y;
    in.bvx = ball_->velocity.linear.x;
    in.bvy = ball_->velocity.linear.y;
  }
  if (ball_sensor_) {
    in.have_ball_sensor = true;
    in.ball_sensor_range = ball_sensor_->range;
    in.ball_sensor_max = ball_sensor_->max_range;
  }
  in.mates_fresh = mates_ && (now() - mates_stamp_).seconds() < teammate_timeout_s_;
  if (in.mates_fresh) {
    for (const auto & s : mates_->players) {
      MateState m;
      m.id = s.id;
      m.action = s.action;
      m.state = s.state;
      m.role = s.role;
      m.haveball = s.haveball;
      for (size_t k = 0; k < s.orders.size() && k < static_cast<size_t>(MAX_ROBOT_NUM); ++k) {
        m.orders[k] = s.orders[k];
      }
      m.x = s.position.position.x;
      m.y = s.position.position.y;
      m.yaw = yaw_of(s.position.orientation);
      m.ball_distance = s.ball.distance;
      m.ball_angle = s.ball.angle;
      in.mates.push_back(m);
    }
  }
  if (obstacles_) {
    for (const auto & p : obstacles_->poses) {in.obstacles.emplace_back(p.position.x, p.position.y);}
  }
  musashi_behavior::fill_world(data_, in, robot_id_, attack_direction_, muGetTickCount());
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
