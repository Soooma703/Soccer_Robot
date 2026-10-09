#ifndef __HEADER_MOTORS__
#define __HEADER_MOTORS__

#include <musashi.h>
#include <mutex>
#include "../../musashi_player_base.hpp"
#include "../../3rdparty/epos/include/EposCmd.h"

// モーターの数
#define MOTOR_NUM   5

// ホイール半径 [m]
const double WHEEL_RADIUS = 0.057; // 0.050

// 中心からホイールまでの長さ [m]
const double WHEEL_LENGTH = 0.212;

// 速度[m/s] <-> 角速度 [rad/m]
const double V_TO_RPM = 60.0 / (2.0 * M_PI);
const double RPM_TO_V = 1.0 / V_TO_RPM;

// Motorsクラス
class Motors : public MusashiPlayerBase {
public:
	// コンストラクタとデストラクタ
	Motors(Config::Manager *pConfig);
	~Motors();

	// 初期化
	int initialize(void);

	//サーボオンオフ
	void enable(void);
	void disable(void);

	// 終了
	void finalize(void);

	// 速度設定
	void setSpeed(double vx, double vy, double vr, int &r1, int &r2, int &r3, mutex &mtx);
	// フィンガー速度設定
	void setFingerSpeed(int commnad, double rpmr, double rpml, mutex &mtx);

	// 速度取得
	int getSpeed(double &vx, double &vy, double &vr, int &r1, int &r2, int &r3, int &r4, int &r5, mutex &mtx);
	// フィンガー速度取得
	int getFingerSpeed(double &vx, double &vy, double &vr, mutex &mtx);
	// 電流値取得
	int getCurrent(int num);

private:
	void showError(DWORD error);

private:
	// 外部からアクセスできないメンバ
	HANDLE keyHandle;
	//HANDLE motors[MOTOR_NUM];           // デバイスハンドル
	//int    ports[MOTOR_NUM];            // ポート番号
	int    nodes[MOTOR_NUM];            // ノードID
	//int    baudrates[MOTOR_NUM];        // ボーレート
	//int    timeouts[MOTOR_NUM];         // タイムアウト
	int    maxSpeeds[MOTOR_NUM];        // 最大速度
	double gearRatios[MOTOR_NUM];       // ギヤ比
};

#endif
