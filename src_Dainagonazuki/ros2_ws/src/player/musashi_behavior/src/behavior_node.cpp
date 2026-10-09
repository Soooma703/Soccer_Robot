#include "musashi_behavior/behavior_node.hpp"

namespace musashi_behavior
{

BehaviorNode::BehaviorNode(const rclcpp::NodeOptions & options)
: Node("behavior_node", options)
{
  // ---------------------------------------------------------
  // サブスクライバーの初期化
  // ---------------------------------------------------------
  ball_sub_ = this->create_subscription<musashi_player_msgs::msg::Object2D>(
    "/vision/ball", rclcpp::SensorDataQoS(),
    [this](const musashi_player_msgs::msg::Object2D::SharedPtr /*msg*/) {
      // Data構造体へのPack処理
    });

  obstacles_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
    "/vision/obstacles", rclcpp::SensorDataQoS(),
    [this](const geometry_msgs::msg::PoseArray::SharedPtr /*msg*/) {
      // Data構造体へのPack処理
    });

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::SensorDataQoS(),
    [this](const nav_msgs::msg::Odometry::SharedPtr /*msg*/) {
      // Data構造体へのPack処理
    });

  // コーチボックスからのレフェリーコマンド（Reliableで確実に受け取る）
  ref_cmd_sub_ = this->create_subscription<musashi_msgs::msg::RefereeCmd>(
    "/game_state", rclcpp::QoS(10),
    [this](const musashi_msgs::msg::RefereeCmd::SharedPtr /*msg*/) {
      // StateMachine(Role, Action等)の更新処理
    });

  // ---------------------------------------------------------
  // パブリッシャーの初期化
  // ---------------------------------------------------------
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
    "/cmd_vel", rclcpp::SensorDataQoS());

  actuator_cmd_pub_ = this->create_publisher<musashi_player_msgs::msg::ActuatorCmd>(
    "/hw/actuators", rclcpp::QoS(10));

  // Wifi通信モジュールに代わる、コーチボックス・チーム間通信
  team_comm_pub_ = this->create_publisher<musashi_msgs::msg::PlayerState>(
    "/team_comm", rclcpp::QoS(10));

  // ---------------------------------------------------------
  // 定期実行タイマー (100Hz = 10ms周期)
  // ---------------------------------------------------------
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(10),
    std::bind(&BehaviorNode::process_behavior, this));

  RCLCPP_INFO(this->get_logger(), "BehaviorNode (AI) has been successfully initialized.");
}

BehaviorNode::~BehaviorNode()
{
}

void BehaviorNode::process_behavior()
{
  // Strict Wrapping:
  // ここでレガシーな `behavior_main()` を呼び出し、ポテンシャル計算等を行います。
  
  // 1. ハードウェアへの速度指令の Publish
  geometry_msgs::msg::Twist cmd_msg;
  cmd_msg.linear.x = 0.5; // 例: 0.5 m/s 前進
  cmd_msg.linear.y = 0.0;
  cmd_msg.angular.z = 0.0;
  cmd_vel_pub_->publish(cmd_msg);

  // 2. チーム間・コーチボックスへの通信状態 Publish
  // 既存の musashi-ros2-humble パッケージとの互換性のため、musashi_msgs を使用
  musashi_msgs::msg::PlayerState state_msg;
  state_msg.id = 2;       // ID_PLAYER2 等パラメータ化する
  state_msg.role = 1;     // Role::Alpha
  state_msg.haveball = 0;
  team_comm_pub_->publish(state_msg);
}

}  // namespace musashi_behavior

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<musashi_behavior::BehaviorNode>());
  rclcpp::shutdown();
  return 0;
}
