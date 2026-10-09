#include "musashi_vision/vision_node.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace musashi_vision
{

VisionNode::VisionNode(const rclcpp::NodeOptions & options)
: Node("vision_node", options)
{
  // ---------------------------------------------------------
  // パブリッシャーの初期化
  // ---------------------------------------------------------
  // Visionデータは頻繁に更新されるため、ネットワーク負荷を下げるために SensorDataQoS (Best Effort) を採用。
  ball_pub_ = this->create_publisher<musashi_player_msgs::msg::Object2D>(
    "/vision/ball", rclcpp::SensorDataQoS());

  obstacles_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
    "/vision/obstacles", rclcpp::SensorDataQoS());

  lines_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
    "/vision/lines", rclcpp::SensorDataQoS());

  // ---------------------------------------------------------
  // サブスクライバーの初期化
  // ---------------------------------------------------------
  // Odometryを利用して自己位置推定のパーティクルを更新するための購読
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::SensorDataQoS(),
    [this](const nav_msgs::msg::Odometry::SharedPtr /*msg*/) {
      // 処理: オドメトリ情報の更新
    });

  // ---------------------------------------------------------
  // TF2 ブロードキャスターの初期化
  // ---------------------------------------------------------
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // ---------------------------------------------------------
  // 定期実行タイマー (約30fps = 33ms周期)
  // ---------------------------------------------------------
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(33),
    std::bind(&VisionNode::process_vision, this));

  RCLCPP_INFO(this->get_logger(), "VisionNode (Perception) has been successfully initialized.");
}

VisionNode::~VisionNode()
{
}

void VisionNode::process_vision()
{
  // Strict Wrapping:
  // ここでレガシーな `vision_main()` などを呼び出し、画像処理を実行する想定です。
  // その後、抽出されたデータを ROS 2 メッセージに変換して Publish します。

  auto current_time = this->now();

  // 1. ボール情報の Publish
  musashi_player_msgs::msg::Object2D ball_msg;
  ball_msg.position.position.x = 2.0;
  ball_msg.position.position.y = 1.0;
  ball_msg.confidence = 0.95;
  ball_pub_->publish(ball_msg);

  // 2. 障害物情報の Publish (PoseArray を利用することで通信量を削減)
  geometry_msgs::msg::PoseArray obs_msg;
  obs_msg.header.stamp = current_time;
  obs_msg.header.frame_id = "map"; // 障害物は通常フィールド絶対座標で出力
  obstacles_pub_->publish(obs_msg);

  // 3. TF2 Broadcast (map -> odom)
  // 自己位置推定ロジック（Condensation等）の結果から、map原点とodom原点のズレを計算して送信。
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = current_time;
  t.header.frame_id = "map";
  t.child_frame_id = "odom";
  t.transform.translation.x = 0.0;
  t.transform.translation.y = 0.0;
  t.transform.translation.z = 0.0;
  
  tf2::Quaternion q;
  q.setRPY(0, 0, 0.0);
  t.transform.rotation.x = q.x();
  t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z();
  t.transform.rotation.w = q.w();

  tf_broadcaster_->sendTransform(t);
}

}  // namespace musashi_vision

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<musashi_vision::VisionNode>());
  rclcpp::shutdown();
  return 0;
}
