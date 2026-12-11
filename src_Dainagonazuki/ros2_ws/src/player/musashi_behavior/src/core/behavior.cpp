#include "./behavior.h"
#include <time.h>
#include "./inplay/inplay.h"
namespace musashi_behavior{

// --------------------------------------------------------------------------
// Behavior::Behavior()
// コンストラクタです。Behaviorクラスを生成する際に呼び出されます。
// --------------------------------------------------------------------------
Behavior::Behavior()
{
	// 変数の初期化
	// pConfig removed; HAVE_BALL_* defaults below, overridable with set_have_ball().

	illegalTime = muGetTickCount();
	runStart = posStart = muGetTickCount();
	haveBall.distance = 0.43;  // player.ini [BEHAVIOR] HAVE_BALL_DISTANCE default
	haveBall.angle = 20.0 * DEG_TO_RAD;  // HAVE_BALL_ANGLE default
	Now_Player = 0;
	Last_Player = 0;
}

// --------------------------------------------------------------------------
// Behavior::~Behavior()
// デストラクタです。Behaviorクラスを破棄する際に呼び出されます。
// --------------------------------------------------------------------------
Behavior::~Behavior()
{
}

// --------------------------------------------------------------------------
// Behavior::initialize(データ)
// Behaviorの初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Behavior::initialize(Data &data)
{
#if INPLAY_PASS
	//パス地点選択用のマップ作成
	passmap.initialize();
#endif
	/*
	* 2017.7 Aoyama
	* シュートポイントの初期化　定数値代入
	*/

	//#define KICKER_VERY_LOW			(0x0001)
	//#define KICKER_LOW				(0x0002)
	//#define KICKER_MID				(0x0003)
	//#define KICKER_HIGH				(0x0004)
	//#define KICKER_VERY_HIGH		    (0x0005)
	//#define KICKER_MAX_HIGH		    (0x0008)
	//#define KICKER_GROUNDER			(0x0006)

	////ロボフェス用シュートポイント
	//shootpoints[0].x = 1.0;
	//shootpoints[0].y = 1.0;
	//shootpoints[0].angle = -18.44 * DEG_TO_RAD;
	//shootpoints[0].height = KICKER_LOW; //KICKER_VERY_HIGH;
	//shootpoints[0].power = KICKER_MAX_POWER;

	//shootpoints[1].x = 1.0;
	//shootpoints[1].y = -1.0;
	//shootpoints[1].angle = 18.44 * DEG_TO_RAD;
	//shootpoints[1].height = KICKER_LOW;
	//shootpoints[1].power = KICKER_MAX_POWER;

	//shootpoints[2].x = 0.0;
	//shootpoints[2].y = 0.0;
	//shootpoints[2].angle = 0.00 * DEG_TO_RAD;
	//shootpoints[2].height = KICKER_MID;
	//shootpoints[2].power = KICKER_MAX_POWER;

	//shootpoints[3].x = 1.0;
	//shootpoints[3].y = 2.0;
	//shootpoints[3].angle = -33.69 * DEG_TO_RAD;
	//shootpoints[3].height = KICKER_MAX_HIGH;
	//shootpoints[3].power = KICKER_MAX_POWER;

	//shootpoints[4].x = 1.0;
	//shootpoints[4].y = -2.0;
	//shootpoints[4].angle = 33.69 * DEG_TO_RAD;
	//shootpoints[4].height = KICKER_MAX_HIGH;
	//shootpoints[4].power = KICKER_MAX_POWER;

	//shootpoints[5].x = 0.0;
	//shootpoints[5].y = 2.0;
	//shootpoints[5].angle = -26.56 * DEG_TO_RAD;
	//shootpoints[5].height = KICKER_VERY_HIGH;
	//shootpoints[5].power = KICKER_MAX_POWER;

	//shootpoints[6].x = 0.0;
	//shootpoints[6].y = -2.0;
	//shootpoints[6].angle = 26.56 * DEG_TO_RAD;
	//shootpoints[6].height = KICKER_VERY_HIGH;
	//shootpoints[6].power = KICKER_MAX_POWER;

	/////日本大会用シュートポイント//////
	shootpoints[0].x = 6.0;
	shootpoints[0].y = 3.0;
	shootpoints[0].angle = -45 * DEG_TO_RAD;
	shootpoints[0].height = KICKER_LOW; //KICKER_VERY_HIGH;
	shootpoints[0].power = KICKER_MAX_POWER;

	shootpoints[1].x = 6.0;
	shootpoints[1].y = -3.0;
	shootpoints[1].angle = 50 * DEG_TO_RAD;
	shootpoints[1].height = KICKER_LOW;
	shootpoints[1].power = KICKER_MAX_POWER;

	shootpoints[2].x = 4.0;
	shootpoints[2].y = 0.0;
	shootpoints[2].angle = 7 * DEG_TO_RAD;
	shootpoints[2].height = KICKER_MID;
	shootpoints[2].power = KICKER_MAX_POWER;

	shootpoints[3].x = 3.0;
	shootpoints[3].y = 3.0;
	shootpoints[3].angle = -25 * DEG_TO_RAD;
	shootpoints[3].height = KICKER_MAX_HIGH;
	shootpoints[3].power = KICKER_MAX_POWER;

	shootpoints[4].x = 3.0;
	shootpoints[4].y = -3.0;
	shootpoints[4].angle = 25 * DEG_TO_RAD;
	shootpoints[4].height = KICKER_MAX_HIGH;
	shootpoints[4].power = KICKER_MAX_POWER;

	shootpoints[5].x = 1.0;
	shootpoints[5].y = 2.0;
	shootpoints[5].angle = -17 * DEG_TO_RAD;
	shootpoints[5].height = KICKER_VERY_HIGH;
	shootpoints[5].power = KICKER_MAX_POWER;

	shootpoints[6].x = 0.0;
	shootpoints[6].y = -2.0;
	shootpoints[6].angle = 10 * DEG_TO_RAD;
	shootpoints[6].height = KICKER_VERY_HIGH;
	shootpoints[6].power = KICKER_MAX_POWER;


	for (int i = 0; i < MAX_ROBOT_NUM; i++) pass_available_id[i] = 1;

	return 1;
}

// --------------------------------------------------------------------------
// Behavior::main(データ)
// メイン処理
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Behavior::main(Data &data)
{
	// マルチスレッド無効時
	if (data.SRloopTime == -1.0){
		data.SRloopTime = data.loopTime;
	}

	//計測用関数
	clock_t start, end, start_all, end_all;

	// 指令値を初期化
	hardware = HardwareData();

	// 実測値を取得
	hardware.motors.real = data.hardware.motors.real;

	// 行動選択
	choice(data);
	if (strategy_version() >= 2) v2SetPlayExit(data);

#if INPLAY_PASS
	// ロールが切り替わっている時、betaの行動範囲を選択
	if (data.lastRole != data.role){
		data.choice_area = 1;
		data.pass_state = 0;
	}

	static int count = 0;
	if (count > trigger){
		//パス成功確率の高い地点を算出
		passmap.makepassmap(data);
		count = 0;
	}
	else{
		count++;
	}
#endif

	// 行動実行
	// Ver2 tactics take over in play; set-plays keep the legacy code.
	if (strategy_version() >= 2 && data.action == Action::InPlay) v2Run(data);
	else if (strategy_version() >= 2 && v2HoldOff(data)) {}
	else if (data.role == Role::Goalie) goalieRun(data);
	else                           run(data);

	// 加速度・角加速度を計算
	// Ver2: ramp from the last command we sent, not from the measured velocity. The
	// measured velocity lags the command (motor and network latency), so ramping from
	// it cut the real acceleration to a third with 0.07 s of actuation delay (3D arena,
	// 2026-12-11): the goalie could not get across in time.
	static double last_cmd[3] = {0.0, 0.0, 0.0};
	const bool ramp_from_cmd = strategy_version() >= 2 && v2_cmd_ramp();
	const double base_vx = ramp_from_cmd ? last_cmd[0] : hardware.motors.real.vx;
	const double base_vy = ramp_from_cmd ? last_cmd[1] : hardware.motors.real.vy;
	const double base_vr = ramp_from_cmd ? last_cmd[2] : hardware.motors.real.vr;
	double ax = (hardware.motors.command.vx - base_vx) / (data.SRloopTime * 0.001);
	double ay = (hardware.motors.command.vy - base_vy) / (data.SRloopTime * 0.001);
	double ar = (hardware.motors.command.vr - base_vr) / (data.SRloopTime * 0.001);

	// 角加速度を正規化
	double theta = fabs(ar);
	if (theta > MAX_ANGULAR_ACC) ar *= MAX_ANGULAR_ACC / theta;

	// 加速度を正規化
	double norm = sqrt(ax*ax + ay*ay);
	if (norm > MAX_LINEAR_ACC) {
		ax *= MAX_LINEAR_ACC / norm;
		ay *= MAX_LINEAR_ACC / norm;
	}

	//補正後の指令値
	//hardware.motors.command.vx = hardware.motors.real.vx     + ax * (data.SRloopTime * 0.001);
	//hardware.motors.command.vy = hardware.motors.real.vy     + ay * (data.SRloopTime * 0.001);
	//hardware.motors.command.vr = hardware.motors.real.vr     + ar * (data.SRloopTime * 0.001);

	data.hardware.com.motor.vx = base_vx + ax * (data.SRloopTime * 0.001);
	data.hardware.com.motor.vy = base_vy + ay * (data.SRloopTime * 0.001);
	data.hardware.com.motor.vr = base_vr + ar * (data.SRloopTime * 0.001);
	last_cmd[0] = data.hardware.com.motor.vx;
	last_cmd[1] = data.hardware.com.motor.vy;
	last_cmd[2] = data.hardware.com.motor.vr;

	//if (data.action == Action::Stop) {
	//    static int open = 0;
	//    if (muKeyPush(VK_SPACE)) open ^= 1;
	//    if (open) hardware.finger = FINGER_OPEN;
	//    //if (muKeyDown(VK_UP)) hardware.faulhaber.command.x = 1.0;
	//}

	// 指令値を代入
	data.hardware.arm = hardware.arm;
	data.hardware.motors = hardware.motors;
	data.hardware.finger = hardware.finger;
	data.hardware.kicker = hardware.kicker;

	// 過去の情報
	data.lastAction = data.action;
	data.lastState = data.state;
	data.lastRole = data.role;

	return 1;
}

// --------------------------------------------------------------------------
// Behavior::finalize(引数なし)
// Behaviorの終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::finalize(void)
{
#if INPLAY_PASS
	passmap.finalize();
#endif
}
}  // namespace musashi_behavior
