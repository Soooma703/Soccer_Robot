// Copyright 2026 Hibikino-Musashi
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int8.hpp>

#include "musashi_msgs/msg/player_state.hpp"
#include "musashi_msgs/msg/player_states.hpp"
#include "musashi_msgs/msg/referee_cmd.hpp"
#include "musashi_player_msgs/msg/object2_d.hpp"

#include "musashi_geometry/field.hpp"
#include "musashi_behavior/world_model.hpp"

namespace musashi_behavior
{

class Behavior;

// One robot's strategy. All topic names are relative so the node runs under
// a per-robot namespace such as /blue/robot2. Inputs are in the shared map
// frame and are converted to the team frame (+x = opponent goal) here.
class BehaviorNode : public rclcpp::Node
{
public:
  explicit BehaviorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~BehaviorNode() override;

  // Exposed for tests.
  const WorldModel & world() const {return data_;}

private:
  void on_timer();
  void fill_world();
  void publish_outputs();

  // parameters
  int robot_id_{2};
  int goalie_id_{1};
  std::string team_;
  std::vector<std::string> team_aliases_;
  int attack_direction_{1};
  double teammate_timeout_s_{1.0};
  double ball_timeout_s_{0.5};
  musashi_geometry::FieldDims field_;

  // latest inputs (map frame)
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr pose_;
  nav_msgs::msg::Odometry::SharedPtr odom_;
  musashi_player_msgs::msg::Object2D::SharedPtr ball_;
  rclcpp::Time ball_stamp_;
  geometry_msgs::msg::PoseArray::SharedPtr obstacles_;
  sensor_msgs::msg::Range::SharedPtr ball_sensor_;
  musashi_msgs::msg::PlayerStates::SharedPtr mates_;
  rclcpp::Time mates_stamp_;

  WorldModel data_;
  std::unique_ptr<Behavior> behavior_;
  rclcpp::Time last_kick_;
  int last_finger_{-1};

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<musashi_player_msgs::msg::Object2D>::SharedPtr ball_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr obstacles_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr ball_sensor_sub_;
  rclcpp::Subscription<musashi_msgs::msg::PlayerStates>::SharedPtr mates_sub_;
  rclcpp::Subscription<musashi_msgs::msg::RefereeCmd>::SharedPtr referee_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr kick_pub_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr finger_pub_;
  rclcpp::Publisher<musashi_msgs::msg::PlayerState>::SharedPtr state_pub_;

  rclcpp::TimerBase::SharedPtr timer_;
  OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace musashi_behavior
