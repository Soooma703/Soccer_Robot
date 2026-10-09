#ifndef MUSASHI_BEHAVIOR__BEHAVIOR_NODE_HPP_
#define MUSASHI_BEHAVIOR__BEHAVIOR_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <musashi_player_msgs/msg/object2_d.hpp>
#include <musashi_player_msgs/msg/actuator_cmd.hpp>
// コーチボックス互換用のメッセージ
#include <musashi_msgs/msg/referee_cmd.hpp>
#include <musashi_msgs/msg/player_state.hpp>

namespace musashi_behavior
{

/**
 * @brief レガシーな behavior.cpp をカプセル化するAI（Behavior）ノード。
 * 
 * 「Strict Wrapping（厳格なラッピング）」に基づき、ポテンシャル場アルゴリズムや
 * 複雑なステートマシン（OffenceState等）の計算ロジックは一切改変しません。
 * 
 * 通信構成:
 * - 外部との通信（コーチボックス等）には既存の `musashi_msgs` を利用します。
 * - 内部の他モジュール（Vision, Hardware）との通信には `musashi_player_msgs` と
 *   ROS 2標準のメッセージを活用し、疎結合を実現します。
 */
class BehaviorNode : public rclcpp::Node
{
public:
  /**
   * @brief BehaviorNode のコンストラクタ
   * @param options ノードの初期化オプション
   */
  explicit BehaviorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  virtual ~BehaviorNode();

private:
  /**
   * @brief 定期的に呼び出されるメインのAI処理ループ。
   * 
   * サブスクライバ経由で集約されたVision、Odometry、Referee情報を
   * レガシーの `Data` 構造体にパックし、既存の行動計算ロジックを呼び出します。
   * 計算結果として得られた速度ベクトル等は、UnpackしてPubishされます。
   */
  void process_behavior();

  // サブスクライバー
  rclcpp::Subscription<musashi_player_msgs::msg::Object2D>::SharedPtr ball_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr obstacles_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<musashi_msgs::msg::RefereeCmd>::SharedPtr ref_cmd_sub_;

  // パブリッシャー
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<musashi_player_msgs::msg::ActuatorCmd>::SharedPtr actuator_cmd_pub_;
  rclcpp::Publisher<musashi_msgs::msg::PlayerState>::SharedPtr team_comm_pub_;

  // タイマー
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace musashi_behavior

#endif  // MUSASHI_BEHAVIOR__BEHAVIOR_NODE_HPP_
