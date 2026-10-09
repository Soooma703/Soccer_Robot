#ifndef __HEADER_DEFENCE__
#define __HEADER_DEFENCE__

#include ".\inplay.h"
#include "..\behavior.h"

#define DEFENCE_PATTERN   0  // 0: defence_default(Data &data)   1: blockDefence(Data &data)
                             // 2: challenge_cover(Data &data)

#define OPP_HAVEBALL 0.5  
// 敵がボールを持ってるかの閾値[m]
#define DEFENCE_LIMIT_X 0.0      // DF（後衛）ロボットのx方向行動範囲
//#define DF_TEST_NUM 3   // シミュレータでのDFテスト用（実機ではコメントアウト！）

// ブロック＆カバー関数内パラメータ
#define ATTACK_TIME 0                           // 敵の攻撃にかかる時間を考慮
#define OPP_SHOOT_THREAT 0                      // 敵のシュート脅威度を考慮
#define CON_MATE 0                              // 味方の守備貢献度を考慮
const double gravity = 9.8;                     // 重力加速度 [m/s^2]
const double v_opp = 3.5;                       // 敵移動速度 [m/s]
const double v_shoot = 10.0;                     // 敵シュート初速 [m/s]
const double v_pass = 6.0; //7.5;                      // 敵パス速度 [m/s]
const double angular_opp = M_PI;                // 敵回転速度 [rad/s]
const double angle_shoot = 30.0 * DEG_TO_RAD;   // シュート射出角度 [rad]
const double height_robot = 0.8;                // 自ロボットの高さ [m]
const double width_robot = 0.52-0.135 ;                 // 自ロボットの幅 [m]
const double width_opp = 0.5;                   // 敵ロボットの幅 [m]
const double BLOCK_DISTANCE_DEF = 1.5;          // シュートブロックデフォルト距離
const double BLOCK_OFFSET = 0.2;                // シュートブロック距離オフセット（計算値よりちょっと詰める）
const double cover_dis = 2.5;                   // ドリブル突破カバー距離
const double cover_angle = 60.0 * DEG_TO_RAD;   // ドリブル突破カバー角度上限
const double cover_distoline = 2.0;             // ドリブル突破カバー　シュートラインまでの距離の上限
const double block_dis_gain = 1.0;

#endif