#include <mutex>

#include "./behavior.h"
#include "../hardware/hardware.h"

// --------------------------------------------------------------------------
// Behavior::remote(Data &data)
// リモート操縦
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::remote(Data &data)
{
	static int shaked = 0, buttonPlus = 0, buttonMinus = 0;
	int finger_motor_speed = 0;
	static double last = 0;
	static double offset = data.position.angle;
	double velocity = 0.0, angle = 0.0, omega = 0.0;

	Motors *fMotors;

	// リモートでの行動
	switch (data.action) {
	case Action::Remote::Go:        move(1.0, 0.0, 0.0); break;
	case Action::Remote::Back:      move(1.0, M_PI, 0.0); break;
	case Action::Remote::Left:      move(1.0, M_PI / 2, 0.0); break;
	case Action::Remote::Right:     move(1.0, -M_PI / 2, 0.0); break;
	case Action::Remote::TurnLeft:  move(0.0, 0.0, 2.0); break;
	case Action::Remote::TurnRight: move(0.0, 0.0, -2.0); break;
	default:
		// オフセット調整
		if (GetWiiState(Wii_BUTTON_C)) offset = data.position.angle;

		// 十字キーの上下で前進後退
		if (GetWiiState(Wii_UP) || GetWiiState(Wii_DOWN)) {
			velocity = 1.5;
			if (GetWiiState(Wii_DOWN)) angle = M_PI;
		}

		if (muKeyPush('J')) {
			velocity = 1.0;
		}
		if (muKeyPush('K')) {
			velocity = 1.0;
			angle = M_PI;
		}

		if ((GetWiiState(Wii_BUTTON_B) && GetWiiState(Wii_RIGHT)) || (GetWiiState(Wii_BUTTON_B) && GetWiiState(Wii_LEFT))) {
			velocity = 1.0;
			angle = M_PI / 2;
			if (GetWiiState(Wii_RIGHT)) {
				angle = -angle;
			}
		}

		if (muKeyPush('N')) {
			velocity = 1.0;
			angle = M_PI / 2;
		}
		if (muKeyPush('M')) {
			velocity = 1.0;
			angle = -M_PI / 2;
		}

	

		if (!GetWiiState(Wii_BUTTON_B)) {
			// 十字キーの左右で旋回
			if (GetWiiState(Wii_LEFT))  omega = 1.0;
			if (GetWiiState(Wii_RIGHT)) omega = -1.0;
		}

		if (muKeyPush(VK_F6)) {
			omega = 1.0;
		}
		if (muKeyPush(VK_F7)) {
			omega = -1.0;
		}

		// スティックで移動
		if (abs(GetWiiState(Wii_NUNCHUCK_X)) > 1 || abs(GetWiiState(Wii_NUNCHUCK_Y)) > 1) {
			// 速度
			velocity = 0.1 * muDistance(0.0, 0.0, (double)GetWiiState(Wii_NUNCHUCK_X), (double)GetWiiState(Wii_NUNCHUCK_Y));
			if (velocity > MAX_VELOCITY) velocity = MAX_VELOCITY;

			// 進行方向
			angle = muLimit2PI(offset + GetWiiState(Wii_NUNCHUCK_ANGLE)*DEG_TO_RAD - data.position.angle - data.speed.theta * data.loopTime * 0.001);
		}

		// ボール注視
		if (GetWiiState(Wii_BUTTON_Z)) omega = data.ball.angle;

		// Wiiリモコンを振る
		if (GetWiiState(Wii_SHAKE)) {
			shaked = 1;
			last = muGetTickCount();
		}

		// 拡張機・
		if (data.role == Role::Goalie) {
			if (GetWiiState(Wii_PLUS))  hardware.arm = ARM_RIGHT;
			if (GetWiiState(Wii_MINUS)) hardware.arm = ARM_LEFT;
		}
		else
		{

			//+ボタンを押したとき
			if (GetWiiState(Wii_PLUS)) {
				hardware.finger = FINGER_OPEN;
				/*mutex mtx;
				data.hardware.finger = FINGER_OPEN;
				fMotors->setFingerSpeed(data.hardware.finger, 10, 10, mtx);
				buttonPlus = 1;*/
				
			}
			if (buttonPlus && !GetWiiState(Wii_PLUS)) {
				buttonPlus = 0;
			}
			//printf("FINGER_OPEN\n");
			// -ボタンを押したとき
			if (GetWiiState(Wii_MINUS)) {
				data.hardware.finger = FINGER_CLOSE;
				buttonMinus = 1;
			}
			if (buttonMinus && !GetWiiState(Wii_MINUS)) {
				buttonMinus = 0;
			}		//printf("FINGER_CLOSE\n");

			if (GetWiiState(Wii_HOME)) {
				hardware.finger = FINGER_OPEN;
			}

			// Wiiリモコンを振ったとき
			if (shaked) {
				// キック力
				double power = sqrt(pow2((double)GetWiiState(Wii_X_AXIS)) + (double)pow2(GetWiiState(Wii_Y_AXIS)) + (double)pow2(GetWiiState(Wii_Z_AXIS)));

				// 500ms後に解除
				if ((muGetTickCount() - last) > 500) shaked = 0;
				else {
					// 速度アップ
					velocity *= 4.0;
					omega *= 2.0;

					// ボールを持っている
					if (data.haveBall) {
						// Bボタンを押したらキック
						if (GetWiiState(Wii_BUTTON_B)) {
							hardware.kicker.power = KICKER_LOW_POWER;
							if (power > 150)      hardware.kicker.power = KICKER_MAX_POWER;
							else if (power > 100) hardware.kicker.power = KICKER_MID_POWER;
							else                  hardware.kicker.power = KICKER_MIN_POWER;
						}
					}
				}
			}

			if (muKeyPush('1')) hardware.kicker.power = KICKER_MIN_POWER;
			if (muKeyPush('2')) hardware.kicker.power = KICKER_LOW_POWER;
			if (muKeyPush('3')) hardware.kicker.power = KICKER_MID_POWER;
			if (muKeyPush('4')) hardware.kicker.power = KICKER_HIGH_POWER;
			if (muKeyPush('5')) hardware.kicker.power = KICKER_MAX_POWER;
			if (muKeyPush('6')) data.hardware.finger = FINGER_OPEN;

			// 移動
			move(velocity, angle, omega);
			//printf("here! spd : %lf\n", omega);
			break;
		}
	}
}

// --------------------------------------------------------------------------
// Behavior::calibration(データ)
// コンパス校正 ※将来的にCoachBoxからでも実行できるように
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::calibCompass(Data &data)
{
	static double time = 0;

	switch (data.state) {
		// 待機
	case State::Init:
		printf("コンパス校正待機中(サーボONで開始)\n");
		// サーボONで開始
		if (data.hardware.servo_switch == 1) {
			Beep(800, 500);
			time = muGetTickCount();
			data.state = State::InPlay::Ready;
		}
		break;

		// 校正中
	case State::InPlay::Ready:
		// 回る
		move(0.0, 0.0, 0.215 * M_PI);

		// 10秒経過で停止
		if (muGetTickCount() - time > 10700) stop();	//11500 10800

		// 12秒経過で次へ
		if (muGetTickCount() - time > 12000) {	//12000
			data.state = State::InPlay::TimeOver;
			time = muGetTickCount();
		}
		break;

		// 終了
	default:
		data.action = Action::Stop;
		data.state = State::Init;
		break;
	}
}