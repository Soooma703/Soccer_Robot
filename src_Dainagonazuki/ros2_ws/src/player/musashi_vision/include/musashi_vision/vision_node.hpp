#ifndef MUSASHI_VISION__VISION_NODE_HPP_
#define MUSASHI_VISION__VISION_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <musashi_player_msgs/msg/object2_d.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <memory>

namespace musashi_vision
{

/**
 * @brief レガシーな vision.cpp をカプセル化する知覚・外界認識（Perception）ノード。
 * 
 * 「Strict Wrapping（厳格なラッピング）」に基づき、長年調整されてきたOpenCVによる画像処理、
 * パーティクルフィルタ（Condensation）、カルマンフィルタ等の高度な算術アルゴリズムは一切変更せず、
 * ROS 2ノードの中でそのまま呼び出します。
 * 本ノードはカメラ画像の処理結果（ボール位置、障害物、白線等）を ROS 2 トピックとして公開し、
 * 自己位置推定（Localization）結果として map -> odom の TF をブロードキャストします。
 */
class VisionNode : public rclcpp::Node
{
public:
  /**
   * @brief VisionNode のコンストラクタ
   * @param options ノードの初期化オプション
   */
  explicit VisionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  virtual ~VisionNode();

private:
  /**
   * @brief 定期的に呼び出されるメインのビジョン処理ループ。
   * 
   * レガシーシステムの `looptime_vision_main` の周期に合わせたタイマー処理です。
   * ここで旧来のVision系関数（例えば画像取得 -> ボール認識 -> カルマンフィルタ）を叩き、
   * その結果を musashi_player_msgs::msg::Object2D 等にパックして Publish します。
   */
  void process_vision();

  // パブリッシャー
  rclcpp::Publisher<musashi_player_msgs::msg::Object2D>::SharedPtr ball_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr obstacles_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr lines_pub_;

  // サブスクライバー (必要に応じてカメラ画像のサブスクリプションを追加)
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  // TF2 ブロードキャスター
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // タイマー
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace musashi_vision

#endif  // MUSASHI_VISION__VISION_NODE_HPP_
