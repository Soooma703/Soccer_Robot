#ifndef MUSASHI_HARDWARE__HARDWARE_NODE_HPP_
#define MUSASHI_HARDWARE__HARDWARE_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <musashi_player_msgs/msg/actuator_cmd.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <memory>

namespace musashi_hardware
{

/**
 * @brief レガシーな hardware.cpp をカプセル化するハードウェア抽象化レイヤー（HAL）ノード。
 * 
 * 既存のアーキテクチャでは、ハードウェア通信処理とAI処理が1つのプロセス内で密結合していました。
 * 「Strict Wrapping（厳格なラッピング）」戦略に基づき、本ノードは既存のシリアル/イーサネット通信処理を
 * そのままラップし、ROS 2の標準メッセージ（geometry_msgs::msg::Twist 等）およびカスタムメッセージ
 * を用いて外部ノード（Behavior等）と非同期に通信します。
 * これにより、AIコアのアルゴリズムを変更することなく、Pub/Subアーキテクチャへの移行を実現します。
 */
class HardwareNode : public rclcpp::Node
{
public:
  /**
   * @brief HardwareNode のコンストラクタ
   * @param options ノードの初期化オプション
   */
  explicit HardwareNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  virtual ~HardwareNode();

private:
  /**
   * @brief AI（Behaviorノード）から送信される速度コマンド（/cmd_vel）のコールバック。
   * 
   * 大会規定の帯域制限（2.2 Mbps）を考慮し、QoSプロファイルは Best Effort (Sensor Data) としています。
   * 受信したコマンドは、レガシーシステムの HardwareData 構造体に書き戻され、既存の制御ループへ引き渡されます。
   * 
   * @param msg 目標速度（geometry_msgs::Twist）
   */
  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);

  /**
   * @brief Behaviorノードから送信されるアクチュエータコマンド（キッカー等）のコールバック。
   * 
   * @param msg キッカー、フィンガー等の制御情報
   */
  void actuator_cmd_callback(const musashi_player_msgs::msg::ActuatorCmd::SharedPtr msg);

  /**
   * @brief 定期実行されるハードウェアデータ公開用のタイマー処理。
   * 
   * 実際のロボットハードウェア（またはFlatland等のシミュレータ）から読み取ったオドメトリ、
   * IMU、バッテリー状態を ROS 2 トピックとしてパブリッシュします。
   * 同時に、tf2 を用いて odom -> base_link の座標変換をブロードキャストします。
   */
  void publish_hardware_data();

  // サブスクライバー
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<musashi_player_msgs::msg::ActuatorCmd>::SharedPtr actuator_cmd_sub_;

  // パブリッシャー
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;

  // TF2 ブロードキャスター
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // タイマー
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace musashi_hardware

#endif  // MUSASHI_HARDWARE__HARDWARE_NODE_HPP_
