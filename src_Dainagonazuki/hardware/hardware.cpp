#include "./hardware.h"
#include <wii.h>
#include <mutex>


extern "C"{
#include "FingerMotorVelocity.h"
}



// --------------------------------------------------------------------------
// Hardware::Hardware()
// コンストラクタです。Hardwareクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Hardware::Hardware(Config::Manager *pConfig) : MusashiPlayerBase(pConfig)
{
	ethernet = pConfig->find_or_init("HARDWARE", "ETHERNET", 0, "USB-SERIAL = 0, ETHERNET = 1");

	pCamera = new Camera(pConfig);
	pMotors = new Motors(pConfig);

	// シリアルのクラス
	pArm_Serial = new Arm_Serial(pConfig);
	pBsensor_vkicker_Serial = new BSensor_VKicker_Serial(pConfig);
	pCompass_Serial = new Compass_Serial(pConfig);
	pGyro_Serial = new Gyro_Serial(pConfig);
	pKicker_Serial = new Kicker_Serial(pConfig);
	pServo_sw_Serial = new Servo_sw_Serial(pConfig);

	// Ethernet用のクラス
	pCompass = new Compass(pConfig);
	pHaveball = new HaveBall(pConfig);
	pKicker = new Kicker(pConfig);
	pServoMotor = new ServoMotor(pConfig);
	pServo_sw = new Servo_sw(pConfig);
}

// --------------------------------------------------------------------------
// Hardware::~Hardware()
// デストラクタです。Hardwareクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Hardware::~Hardware()
{
}

// --------------------------------------------------------------------------
// Hardware::initialize(データ)
// 初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Hardware::initialize(Data &data)
{
#if USE_CAMERA
	// カメラ初期化
	if (!pCamera->initialize()) {
		muError("カメラの接続を確認してください");
		return 0;
	}
#endif

#if USE_KICKER
	// キッカー初期化
	if (ethernet) {
		if (!pKicker->initialize()) {
			muError("[ETHERNET]キッカーの接続を確認してください");
			return 0;
		}
	}
	else {
		if (!pKicker_Serial->initialize()) {
			muError("[SERIAL]キッカーの接続を確認してください");
			return 0;
		}
	}
#endif

#if USE_MOTORS
	// モータードライバ初期化
	if (!pMotors->initialize()) {
		muError("モータードライバの接続を確認してください");
		return 0;
	}
#endif

#if USE_COMPASS
	// コンパス初期化
	if (ethernet) {
		if (!pCompass->initialize()) {
			muError("[ETHERNET]コンパスの接続を確認してください");
			return 0;
		}
	}
	else {
		if (!pCompass_Serial->initialize()) {
			muError("[SERIAL]コンパスの接続を確認してください");
			return 0;
		}
	}
#endif

#if USE_SERVOSW
	//サーボスイッチ初期化
	if (ethernet) {
		if (!pServo_sw->initialize()) {
			muError("[ETHERNET]サーボスイッチの接続を確認してください");
			return 0;
		}
	}
	else {
		if (!pServo_sw_Serial->initialize()) {
			muError("[SERIAL]サーボスイッチの接続を確認してください");
			return 0;
		}
	}
#endif


#if USE_ARM
	// アーム初期化
	if (!pArm->initialize()) {
		muError("アームの接続を確認してください");
		return 0;
	}
#endif

#if USE_BALLSENSOR 
	if (ethernet) {
		if (!pHaveball->initialize()) {
			muError("[ETHERNET]HaveBallセンサの接続を確認してください");
			return 0;
		}
	}
#endif

#if USE_VARIABLE_KICKER
	if (ethernet) {
		if (!pServoMotor->initialize()) {
			muError("[ETHERNET]サーボモーターの接続を確認してください");
			return 0;
		}
	}
#endif

#if USE_BALLSENSOR || USE_VARIABLE_KICKER
	// ボールセンサ初期化
	if (ethernet) {
		// Ethernet版はない
	}
	else {
		if (!pBsensor_vkicker_Serial->initialize()) {
			muError("[SERIAL]ボールセンサの接続を確認してください");
			return 0;
		}
	}
#endif

#if USE_GYRO
	// ジャイロセンサ初期化
	if (!pGyro->initialize()) {
		muError("[SERIAL]ジャイロセンサの接続を確認してください");
		return 0;
	}
#endif

	return 1;
}

// --------------------------------------------------------------------------
// Hardware::recv(データ)
// 受信
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Hardware::recv(Data &data, mutex &mtx)
{
	mtx.lock();

	if (ethernet)
		data.hardware.servo_switch = pServo_sw->getState();
	else
		data.hardware.servo_switch = pServo_sw_Serial->getswitch();

#if USE_MOTORS
	// 速度&回転数取得
	double vx, vy, vr;
	int r1, r2, r3, r4, r5;
	data.hardware.servo = pMotors->getSpeed(vx, vy, vr, r1, r2, r3, r4, r5, mtx);
	data.hardware.motors.real.vx = vx;
	data.hardware.motors.real.vy = vy;
	data.hardware.motors.real.vr = vr;

	// 回転数
	data.hardware.MoterRPM[0] = r1;
	data.hardware.MoterRPM[1] = r2;
	data.hardware.MoterRPM[2] = r3;
	data.hardware.MoterRPM[3] = r4;
	data.hardware.MoterRPM[4] = r5;

	// オドメトリ
	data.odometry.velocity = hypot(vx, vy);
	data.odometry.angle = atan2(vy, vx);
	data.odometry.omega = vr;

	// 自己速度
	data.speed.x = data.odometry.velocity * cos(data.position.angle + data.odometry.angle);
	data.speed.y = data.odometry.velocity * sin(data.position.angle + data.odometry.angle);
	data.speed.norm = muNorm(data.speed);
	data.speed.theta = muTheta(data.speed);

	// モータ電流値
	for (int i = 0; i < 3; i++) {
		data.hardware.motorscurrent[i] = pMotors->getCurrent(i);
	}

#endif

#if USE_COMPASS
	// 方位センサ
	double angle;
	double last_angle = 0.0;

	if (ethernet){
		angle = pCompass->getAngle();
	}
	else
		angle = pCompass_Serial->getAngle();

	// コンパス校正
	if (data.action == Action::CalibCompass) {
		if (data.state == State::InPlay::Ready) {
			if (ethernet)
				pCompass->calibrate();
			else
				pCompass_Serial->calibrate();
		}
	}

	//if (angle > M_PI) angle = last_angle;

	// ハーフタイム
	if (data.half == FIRST) data.hardware.compass = angle;
	else                    data.hardware.compass = muLimit2PI(angle + M_PI);

	last_angle = angle;
#endif

#if USE_BALLSENSOR
	double tmp_start = muGetTickCount();
	if (ethernet)
		data.hardware.sensored_ball_distance = pHaveball->getDistance();
	else
		data.hardware.sensored_ball_distance = pBsensor_vkicker_Serial->getDistance();
	data.looptime_recv_ballsensor = muGetTickCount() - tmp_start;
#endif

#if USE_GYRO
	// ジャイロセンサ
	static int servoflag = 0;
	if (!servoflag && data.hardware.servo_switch == 1) {
		servoflag = 1;
	}
	if (servoflag && data.hardware.servo_switch == 0) servoflag = 0;
	pGyro->calibrate(servoflag);
	double gyro_angle = pGyro->getGyroAngle();

	data.hardware.gyro = gyro_angle;
	data.hardware.compass = gyro_angle;
	//printf("gyro angle = %f \n", data.hardware.gyro);
#endif

	mtx.unlock();
	return 1;
}


// --------------------------------------------------------------------------
// Hardware::send(データ)
// 送信
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Hardware::send(Data &data, mutex &mtx)
{

#if USE_MOTORS

	//EPOS_on_off
	// 初期値を反転させておく
	static int last_enable = 1 - data.hardware.servo_switch;

	// ボール持ったフラグ
	static int openflag = 0;
	static int opencnt = 0;

	//スイッチが入力されたとき
	//OFFからONになったとき
	if (data.hardware.servo_switch == 1 && last_enable == 0) {
		pMotors->enable();
		last_enable = 1;
	}
	//ONからOFFになったとき
	else if (data.hardware.servo_switch == 0 && last_enable == 1) {
		pMotors->disable();
		last_enable = 0;
	}

	// 前のモータ電流
	static int lastMotorCurrent[3] = { 0 };
	static int lastMotorRPM[3] = { 0 };
	// スリップ判定の閾値[mA]
	const int ThSlipCurrent = 6000;
	const int ThSlipRPM = 600;

	for (int i = 0; i < 3; i++) {
		// 初期化
		if (abs(data.hardware.motorscurrent[i]) < 10000) data.hardware.MotorSlip[i] = 0;

		if (abs(data.hardware.motorscurrent[i]) > abs(lastMotorCurrent[i])) {
			if (abs(lastMotorCurrent[i] - data.hardware.motorscurrent[i]) > ThSlipCurrent) {
				if (abs(data.hardware.MoterRPM[i] - lastMotorRPM[i]) > ThSlipRPM) data.hardware.MotorSlip[i] = 1;
			}
		}
		lastMotorCurrent[i] = data.hardware.motorscurrent[i];
		lastMotorRPM[i] = data.hardware.MoterRPM[i];
	}

	// 車輪の回転速度を設定
	double vx, vy, vr;
	vx = data.hardware.motors.command.vx;
	vy = data.hardware.motors.command.vy;
	vr = data.hardware.motors.command.vr;

	int r1, r2, r3;
	pMotors->setSpeed(vx, vy, vr, r1, r2, r3, mtx);

	data.hardware.TargetMoterRPM[0] = r1;
	data.hardware.TargetMoterRPM[1] = r2;
	data.hardware.TargetMoterRPM[2] = r3;

#endif

#if USE_KICKER
	// キッカー
	static double kickerTime = muGetTickCount();

	// キーボードF7でキック
	if (muKeyPush(VK_F7)) {
		data.hardware.kicker.power = KICKER_MIN_POWER;
	}

	if (data.hardware.kicker.power > 0) {
		// 待機時間チェック
		if (muGetTickCount() - kickerTime < KICKER_WAIT_TIME)
			data.hardware.kicker.power = 0;
		else
			kickerTime = muGetTickCount();
	}

	// 送信
	if (ethernet)
		pKicker->activate(data.hardware.kicker.power);
	else
		pKicker_Serial->activate(data.hardware.kicker.power);

#endif

#if USE_VARIABLE_KICKER
	if (data.hardware.variablekicker.height > 0) {
		if (ethernet)
			data.hardware.variablekicker.result = pServoMotor->set(data.hardware.variablekicker.height, 0);
		else
			data.hardware.variablekicker.result = pBsensor_vkicker_Serial->set(data.hardware.variablekicker.height, 0);
	}

#endif


	////ボールが半径2m外にあるとき
	//if (2 < data.ball.distance) {
	//	data.hardware.finger = FINGER_STOP;
	//}


	//if (0 <= data.ball.distance && data.ball.distance < 2) {
	//	data.hardware.finger = FINGER_OPEN; //フィンガー回転
	//}
	//else {
	//	data.hardware.finger = FINGER_STOP; //フィンガー停止
	//}
	

	// Action Stop or Position全部 or Dropball or Calib 中
	// フィンガー停止
	data.hardware.finger = FINGER_CLOSE;
	
	if (muKeyDown('6') || GetWiiState(Wii_PLUS)) {
		data.hardware.finger = FINGER_OPEN;
	}
	else if (data.action == Action::Stop
		|| data.action == Action::Position::MyCornerKick 
		|| data.action == Action::Position::MyFreeKick 
		|| data.action == Action::Position::MyGoalKick 
		|| data.action == Action::Position::MyKickOff 
		|| data.action == Action::Position::MyPenaltyKick 
		|| data.action == Action::Position::MyThrowIn 
		|| data.action == Action::Position::OppCornerKick 
		|| data.action == Action::Position::OppFreeKick 
		|| data.action == Action::Position::OppGoalKick 
		|| data.action == Action::Position::OppKickOff 
		|| data.action == Action::Position::OppPenaltyKick 
		|| data.action == Action::Position::OppThrowIn 
		|| data.action == Action::DropBall 
		|| data.action == Action::CalibCompass
		|| data.action == Action::CalibDistance
		|| data.action == Action::CalibBallDistance) {
		data.hardware.finger = FINGER_STOP;
	}
	else if (0 <= data.ball.distance && data.ball.distance < 2) {
		data.hardware.finger = FINGER_OPEN;
	}

	//if (muKeyPush('6')) data.hardware.finger = FINGER_OPEN;
	//if (GetWiiState(Wii_MINUS)) data.hardware.finger = FINGER_CLOSE;
	//if (GetWiiState(Wii_PLUS)) data.hardware.finger = FINGER_OPEN;

#if USE_FINGER
	//フィンガーの回転速度
	double robotvel, velangle, rpml, rpmr;
	double getball_bias = 0.5;//0.5; // [m] 3.0
	double dribble_bias = 0.0;//3.0; // [m] 2.0
	double fvx, fvy, fvr;

	if (data.haveBall == 0)
	{
		fvx = data.hardware.motors.real.vx - getball_bias;
		fvy = data.hardware.motors.real.vy;
		fvr = data.hardware.motors.real.vr;
		//fvx = data.speed.x;
		//fvy = data.speed.y;
		//fvr = data.speed.theta;

		// ロボットが前後方向に進行方向を変えた時にフィンガーが完全に止まってしまわないようにする
		if (0.0 < fvx && fvx < getball_bias)
			fvx = getball_bias;
		if (-getball_bias < fvx && fvx <= 0.0)
			fvx = -getball_bias;
	}
	else
	{
		fvx = data.hardware.motors.real.vx - dribble_bias;
		fvy = data.hardware.motors.real.vy;
		fvr = data.hardware.motors.real.vr;

		// ロボットが前後方向に進行方向を変えた時にフィンガーが完全に止まってしまわないようにする
		if (0.0 < fvx && fvx < dribble_bias)
			fvx = dribble_bias;
		if (-dribble_bias < fvx && fvx <= 0.0)
			fvx = -dribble_bias;
	}
	//フィンガーの回転速度計算（入力：ロボット速度、速度の角度[deg]、角速度）
	FingerMotorVelocity(fvx, fvy, fvr, &rpmr, &rpml);
	//calcFingerVelocity(fvx, fvy, fvr, &rpmr, &rpml);

	//プーリ比の入力
	double gear_ratio = 2.0; //10.0; // 40 / 18; //
	rpmr = -(rpmr * gear_ratio);
	rpml = rpml * gear_ratio;

	data.hardware.TargetMoterRPM[3] = rpmr;
	data.hardware.TargetMoterRPM[4] = rpml;
	
	// フィンガーの車輪の回転速度を設定
	pMotors->setFingerSpeed(data.hardware.finger, rpmr, rpml, mtx);
#endif

#if USE_ARM
	// アーム
	static double armTime1, armTime2 = muGetTickCount();
	if (data.hardware.arm) {
		// 待機時間チェック
		if (muGetTickCount() - armTime1 < ARM_WAIT_TIME) data.hardware.arm = 0;

		// 継続使用時間チェック
		if (muGetTickCount() - armTime2 > ARM_CONTINIOUS_TIME) {
			data.hardware.arm = 0;
			armTime1 = muGetTickCount();
		}
	}
	else armTime2 = muGetTickCount();

	// 送信
	pArm->activate(data.hardware.arm);
#endif

	return 1;
}

// --------------------------------------------------------------------------
// Hardware::finalize(引数なし)
// 終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Hardware::finalize(void)
{
#if USE_CAMERA
	// カメラ
	pCamera->finalize();
#endif

#if USE_KICKER
	// キッカー
	if (ethernet)
		pKicker->finalize();
	else
		pKicker_Serial->finalize();
#endif

#if USE_MOTORS
	// モータードライバ
	pMotors->finalize();
#endif

#if USE_COMPASS
	// コンパス
	if (ethernet)
		pCompass->finalize();
	else
		pCompass_Serial->finalize();
#endif

#if USE_SERVOSW
	// サーボスイッチ
	if (ethernet)
		pServo_sw->finalize();
	else
		pServo_sw_Serial->finalize();

#endif

#if USE_ARM
	// アーム
	pArm->finalize();
#endif

#if USE_BALLSENSOR 
	if (ethernet)
		pHaveball->finalize();
#endif

#if USE_VARIABLE_KICKER
	if (ethernet)
		pServoMotor->finalize();
#endif

#if USE_BALLSENSOR || USE_VARIABLE_KICKER
	pBsensor_vkicker_Serial->finalize();
#endif

#if USE_GYRO
	pGyro->finalize();
#endif

	delete(pCamera);
	delete(pMotors);

	// シリアルのクラス
	delete(pArm_Serial);
	delete(pBsensor_vkicker_Serial);
	delete(pCompass_Serial);
	delete(pGyro_Serial);
	delete(pKicker_Serial);
	delete(pServo_sw_Serial);

	// Ethernet用のクラス
	delete(pCompass);
	delete(pHaveball);
	delete(pKicker);
	delete(pServoMotor);
	delete(pServo_sw);

}

// --------------------------------------------------------------------------
// Hardware::calcFingerVelocity
// ロボットの現在の移動速度に基づき,ボール回転をコントロールするための
// 左右フィンガー回転速度を計算する
// 引数 :
//	(IN) double vx
//	(IN) double vy
//	(IN) double vr
//	(OUT) double *rpmr
//	(OUT) double *rpmr
// 戻り値 なし
// --------------------------------------------------------------------------
void Hardware::calcFingerVelocity(double vx, double vy, double vr,
	double * rpmr, double * rpml)
{
	//謎のパラメータ(要参照,筑紫さんの論文)
	//wBx,wBy : ロボットの回転により発生するボールの角速度ベクトル(?)
	double wBx, wBy;
	double WB_idx_2;
	double VCL[3];
	double VCR[3];

	//パラメータ計算
	//多分ボール角速度ベクトル(?)
	wBx = vx / -0.108;
	wBy = -(-vy + 0.285*(-vr)) / (-0.108);
	WB_idx_2 = (-0.0*wBx - 0.00883946*wBy) / 0.00622808;

	//接点での速度ベクトル計算
	VCL[0] = wBy * 0.0721 - WB_idx_2 * -0.0508;
	VCL[1] = WB_idx_2 * -0.0613 - wBx * 0.0721;
	VCL[2] = wBx * -0.0508 - wBy * -0.0613;
	VCR[0] = wBy * 0.0721 - WB_idx_2 * -0.0508;
	VCR[1] = WB_idx_2 * 0.0613 - wBx * 0.0721;
	VCR[2] = wBx * -0.0508 - wBy * 0.0613;

	//2018.5.3 tominaga
	//カーペットの状況に応じて変えるゲインを追加
	double gain_fingerv = 1.00;

	//--------------------------------------------------
	// 2018.11.28 Tominaga
	// 以下,元のfinger\FingerVelocity\norm.cppに書かれていた
	// 謎の処理. 意味が分からん. ベクトルのノルム???
	//--------------------------------------------------
	double normL, normR;
	double scale = 0.0;
	double y = 0.0;
	for (int k = 0; k < 3; k++) {
		if (fabs(VCL[k]) > scale) {
			y += 1.0 + y * pow2(scale / fabs(VCL[k]));
			scale = fabs(VCL[k]);
		}
		else {
			y += pow2(fabs(VCL[k] / scale));
		}
	}
	normL = scale * sqrt(y);

	scale = 0.0;
	y = 0.0;
	for (int k = 0; k < 3; k++) {
		if (fabs(VCR[k]) > scale) {
			y += 1.0 + y * pow2(scale / fabs(VCR[k]));
			scale = fabs(VCR[k]);
		}
		else {
			y += pow2(fabs(VCR[k] / scale));
		}
	}
	normR = scale * sqrt(y);
	//--------------------------------------------------

	//両輪速度計算,設定
	*rpml = gain_fingerv * (normL / 0.0295 / 6.2831853071795862 * (VCL[2] / fabs(VCL[2])) * 9.6 * 60.0);
	*rpmr = gain_fingerv * (normR / 0.0295 / 6.2831853071795862 * (VCR[2] / fabs(VCR[2])) *	9.6 * 60.0);

	return;
}
