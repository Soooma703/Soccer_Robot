#include "musashi_hardware/hardware_node.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace musashi_hardware
{

HardwareNode::HardwareNode(const rclcpp::NodeOptions & options)
: Node("hardware_node", options)
{
  // ---------------------------------------------------------
  // サブスクライバーの初期化
  // ---------------------------------------------------------
  // 帯域制限対策として、最新のデータのみが必要な制御指令には SensorDataQoS (Best Effort) を採用。
  // 古いコマンドは破棄されるため、ネットワークキューの滞留を防ぎます。
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel",
    rclcpp::SensorDataQoS(),
    std::bind(&HardwareNode::cmd_vel_callback, this, std::placeholders::_1));

  actuator_cmd_sub_ = this->create_subscription<musashi_player_msgs::msg::ActuatorCmd>(
    "/hw/actuators",
    rclcpp::QoS(10), // 確実な実行が求められるキック操作などは Reliable とする
    std::bind(&HardwareNode::actuator_cmd_callback, this, std::placeholders::_1));

  // ---------------------------------------------------------
  // パブリッシャーの初期化
  // ---------------------------------------------------------
  // 高頻度で出力されるセンサデータ（Odometry, IMU）も SensorDataQoS (Best Effort) とします。
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::SensorDataQoS());
  imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS());
  
  // バッテリー等の低頻度ステータス情報は、確実に届くように Reliable (Transient Local) を採用。
  battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>(
    "/battery", 
    rclcpp::QoS(1).transient_local());

  // ---------------------------------------------------------
  // TF2 ブロードキャスターの初期化
  // ---------------------------------------------------------
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // ---------------------------------------------------------
  // 定期実行タイマー (100Hz = 10ms周期)
  // レガシーコードの通信周期に合わせて変更可能な設計。
  // ---------------------------------------------------------
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(10),
    std::bind(&HardwareNode::publish_hardware_data, this));

  RCLCPP_INFO(this->get_logger(), "HardwareNode (HAL) has been successfully initialized.");
}

HardwareNode::~HardwareNode()
{
}

void HardwareNode::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  // Strict Wrapping:
  // ここで受信したROS 2のTwistメッセージを、レガシーな `Data::hardware.motors.command` 構造にマッピングします。
  // これにより、既存のモーター制御ロジックへの影響を完全に排除します。
  RCLCPP_DEBUG(this->get_logger(), "Received cmd_vel: vx=%.2f, vy=%.2f, vr=%.2f", 
               msg->linear.x, msg->linear.y, msg->angular.z);
}

void HardwareNode::actuator_cmd_callback(const musashi_player_msgs::msg::ActuatorCmd::SharedPtr msg)
{
  // Strict Wrapping:
  // キッカーのパワーやフィンガーの角度等の情報を、レガシー構造体へマッピングします。
  RCLCPP_DEBUG(this->get_logger(), "Received actuator cmd: kicker_power=%d", msg->kicker_power);
}

void HardwareNode::publish_hardware_data()
{
  // 1. レガシーシステム（Data構造体やシリアルポート）からハードウェア状態を取得する想定のダミー処理
  auto current_time = this->now();

  // ---------------------------------------------------------
  // Odometry (オドメトリ) パブリッシュ
  // ---------------------------------------------------------
  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = current_time;
  odom_msg.header.frame_id = "odom";
  odom_msg.child_frame_id = "base_link";
  
  // 位置と姿勢を代入 (Legacy: Odometryクラス相当)
  odom_msg.pose.pose.position.x = 0.0;
  odom_msg.pose.pose.position.y = 0.0;
  
  tf2::Quaternion q;
  q.setRPY(0, 0, 0.0); // ヨー角を設定
  odom_msg.pose.pose.orientation.x = q.x();
  odom_msg.pose.pose.orientation.y = q.y();
  odom_msg.pose.pose.orientation.z = q.z();
  odom_msg.pose.pose.orientation.w = q.w();

  odom_pub_->publish(odom_msg);

  // ---------------------------------------------------------
  // TF2 Broadcast (odom -> base_link)
  // レガシーコードでの独自座標変換を廃止し、ROS 2標準のTF2ツリーを構築します。
  // ---------------------------------------------------------
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = current_time;
  t.header.frame_id = "odom";
  t.child_frame_id = "base_link";
  
  t.transform.translation.x = odom_msg.pose.pose.position.x;
  t.transform.translation.y = odom_msg.pose.pose.position.y;
  t.transform.translation.z = 0.0;
  t.transform.rotation = odom_msg.pose.pose.orientation;

  tf_broadcaster_->sendTransform(t);
}

}  // namespace musashi_hardware

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<musashi_hardware::HardwareNode>());
  rclcpp::shutdown();
  return 0;
}
