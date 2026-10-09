#include "./ballsensor_serial.h"
#include "../kicker/kicker_serial.h"

// --------------------------------------------------------------------------
// BallSensor::BallSensor()
// コンストラクタです。BallSensorクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
BSensor_VKicker_Serial::BSensor_VKicker_Serial(Config::Manager *pConfig) : MusashiPlayerBase(pConfig)
{
	// ポート
	port = pConfig->find_or_init("BALLSENSOR_SERIAL", "PORT", 5, "");
	baud = pConfig->find_or_init("BALLSENSOR_SERIAL", "BAUD", 9600, "");
}

// --------------------------------------------------------------------------
// BallSensor::~BallSensor()
// デストラクタです。BallSensorクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
BSensor_VKicker_Serial::~BSensor_VKicker_Serial()
{
}

// --------------------------------------------------------------------------
// BallSensor::initialize(引数なし)
// BallSensorの初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int BSensor_VKicker_Serial::initialize(void)
{
	printf("Init. BallSensor, VariableKicker...");

	// ポートを開く
	if (!bsensor_vkicker.open(port, baud)) return 0;

	Sleep(0);

	// 完了
	printf("OK!\n");

	return 1;
}

// --------------------------------------------------------------------------
// BallSensor::getDistance(引数なし)
// ボールとの距離を返します
// 距離[mm]
// --------------------------------------------------------------------------
int BSensor_VKicker_Serial::getDistance(void)
{
	char str[32];
	static int  distance = 1000;

	static double last = muGetTickCount();

	if (muGetTickCount() - last > 50) {

		double start = muGetTickCount();
		// ボールセンサにリクエストを送る
		bsensor_vkicker.send("a\n");

		while (muGetTickCount() - start < 100)
		{

			// 方位センサからデータを取得
			if (bsensor_vkicker.recv(str, 32) > 0) {
				// エラーでなければ代入
				//int x, y;
				sscanf(str, "%d\r\n", &distance);

				last = muGetTickCount();
				break;
			}
		}
	}
	return distance;
}

// --------------------------------------------------------------------------
// VariableKicker::set(キック力, オプション)
// キッカーを動作させる
// 戻り値 現在のバリアブルキッカーの状態
// --------------------------------------------------------------------------
int BSensor_VKicker_Serial::set(int height, int option)
{
	const int VARIABLEKICKER_WAIT_TIME = 300;
	static double variablekickerTime = muGetTickCount();
	int result = 0;

	switch (height){
	case KICKER_MAX_HIGH:
		// 待機時間チェック
		if (muGetTickCount() - variablekickerTime > VARIABLEKICKER_WAIT_TIME) {
			bsensor_vkicker.send("6\n");
			variablekickerTime = muGetTickCount();
			result = KICKER_MAX_HIGH;
		}
		else result = KICKER_MOVING;
		break;

	case KICKER_VERY_HIGH:
		// 待機時間チェック
		if (muGetTickCount() - variablekickerTime > VARIABLEKICKER_WAIT_TIME) {
			bsensor_vkicker.send("5\n");
			variablekickerTime = muGetTickCount();
			result = KICKER_VERY_HIGH;
		}
		else result = KICKER_MOVING;
		break;

	case KICKER_HIGH:
		// 待機時間チェック
		if (muGetTickCount() - variablekickerTime > VARIABLEKICKER_WAIT_TIME) {
			bsensor_vkicker.send("4\n");
			variablekickerTime = muGetTickCount();
			result = KICKER_HIGH;
		}
		else result = KICKER_MOVING;
		break;

	case KICKER_MID:
		// 待機時間チェック
		if (muGetTickCount() - variablekickerTime > VARIABLEKICKER_WAIT_TIME) {
			bsensor_vkicker.send("3\n");
			variablekickerTime = muGetTickCount();
			result = KICKER_MID;
		}
		else result = KICKER_MOVING;
		break;

	case KICKER_LOW:
		// 待機時間チェック
		if (muGetTickCount() - variablekickerTime > VARIABLEKICKER_WAIT_TIME) {
			bsensor_vkicker.send("2\n");
			variablekickerTime = muGetTickCount();
			result = KICKER_LOW;
		}
		else result = KICKER_MOVING;
		break;

	case KICKER_VERY_LOW:
		// 待機時間チェック
		if (muGetTickCount() - variablekickerTime > VARIABLEKICKER_WAIT_TIME) {
			bsensor_vkicker.send("1\n");
			variablekickerTime = muGetTickCount();
			result = KICKER_VERY_LOW;
		}
		else result = KICKER_MOVING;
		break;

	case KICKER_GROUNDER:
		// 待機時間チェック
		if (muGetTickCount() - variablekickerTime > VARIABLEKICKER_WAIT_TIME) {
			bsensor_vkicker.send("g\n");
			variablekickerTime = muGetTickCount();
			result = KICKER_GROUNDER;
		}
		else result = KICKER_MOVING;
		break;

	default:
		break;
	}
	return result;
}

// --------------------------------------------------------------------------
// BallSensor::finalize(引数なし)
// BallSensorの終了
// 戻り値 なし
// --------------------------------------------------------------------------
void BSensor_VKicker_Serial::finalize(void)
{
	printf("BallSensor, VariableKicker...");

	// 閉じる
	bsensor_vkicker.close();

	printf("Closed.\n");
}
