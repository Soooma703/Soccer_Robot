#ifndef __HEADER_HARDWARE__
#define __HEADER_HARDWARE__

#include "../musashi_player_base.hpp"
#include "../config_manager.hpp"
#include "./camera/camera.h"
#include "./motors/motors.h"
#include "./finger/FingerMotorVelocity/FingerMotorVelocity.h"

#include "./arm/arm_serial.h"
#include "./ballsensor/ballsensor_serial.h"
#include "./compass/compass_serial.h"
#include "./gyro/gyro_serial.h"
#include "./kicker/kicker_serial.h"
#include "./servo_sw/servo_sw_serial.h"

#include "./haveball/haveball.h"
#include "./compass/compass.h"
#include "./kicker/kicker.h"
#include "./servomotor/servomotor.h"
#include "./servo_sw/servo_sw.h"
#include "../data/data.h"

#include <mutex>

// ハードウェアオプション
#define USE_CAMERA		        1       // カメラ       (0:OFF 1:ON)
#define USE_MOTORS              1      // モーター     (0:OFF 1:ON)
#define USE_KICKER              1       // キッカー     (0:OFF 1:ON)
#define USE_VARIABLE_KICKER     1       // キッカー高さ (0:OFF 1:ON)
#define USE_COMPASS             1       // 方位センサ   (0:OFF 1:ON)
#define USE_SERVOSW				1		// サーボSW		(0:OFF 1:ON)
#define USE_FINGER              1		// フィンガー   (0:OFF 1:ON) motors.hのmotor_numも要変更
#define USE_ARM                 0       // アーム       (0:OFF 1:ON)
#define USE_BALLSENSOR          1      // ボールセンサ (0:OFF 1:ON)
#define USE_GYRO                0       // ジャイロ     (0:OFF 1:ON)

// キッカー用のウェイト
#define KICKER_WAIT_TIME        3000

// フィンガー用のウェイト
#define FINGER_WAIT_TIME        4000
#define FINGER_CONTINIOUS_TIME  1000

// ゴーリーアーム用のウェイト
#define ARM_WAIT_TIME           4000
#define ARM_CONTINIOUS_TIME     1000

// フィンガーオプション
#define FINGER_CLOSE        (0x0000)
#define FINGER_OPEN         (0x0001)
#define FINGER_STOP         (0x0002)

// Hardwareクラス
class Hardware : public MusashiPlayerBase {
public:
	// コンストラクタとデストラクタ
	Hardware(Config::Manager *pConfig);
	~Hardware();

	// 初期化
	int initialize(Data &data);

	// 受信
	int recv(Data &data, mutex &mtx);

	// 送信
	int send(Data &data, 
		mutex &mtx);


	// 終了
	void finalize(void);

	//とりあえずpublicメンバ
	Camera *pCamera;

private:
	void calcFingerVelocity(double vx, double vy, double vr, double *rpmr, double *rpml);

private:
	//メンバ
	int ethernet; // USBシリアル = 0, Ethernet = 1

	Motors *pMotors;

	Arm_Serial *pArm_Serial;
	BSensor_VKicker_Serial *pBsensor_vkicker_Serial;
	Compass_Serial *pCompass_Serial;
	Gyro_Serial *pGyro_Serial;
	Kicker_Serial *pKicker_Serial;
	Servo_sw_Serial *pServo_sw_Serial;

	Compass *pCompass;
	HaveBall *pHaveball;
	Kicker *pKicker;
	ServoMotor *pServoMotor;
	Servo_sw *pServo_sw;
};

#endif