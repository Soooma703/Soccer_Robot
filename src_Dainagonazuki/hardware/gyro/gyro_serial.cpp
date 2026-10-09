#include "./gyro_serial.h"

// --------------------------------------------------------------------------
// Gyro_Serial::Gyro_Serial()
// コンストラクタです。Gyroクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Gyro_Serial::Gyro_Serial(Config::Manager *pConfig) : MusashiPlayerBase(pConfig)
{
	// ポート
	port = pConfig->find_or_init("GYRO_SERIAL", "PORT", 5, "");
	baud = pConfig->find_or_init("GYRO_SERIAL", "BAUD", 115200, "");

	// 初期化
	angle = 0;
	raw = 0;
	offset = 0;
}

// --------------------------------------------------------------------------
// Gyro_Serial::~Gyro_Serial()
// デストラクタです。Gyroクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Gyro_Serial::~Gyro_Serial()
{
	printf("GyroSensor...Closed.\n");
}

// --------------------------------------------------------------------------
// Gyro_Serial::initialize(引数なし)
// Gyroの初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Gyro_Serial::initialize(void)
{
	printf("Init. Gyro...");

	// ポートを開く
	if (!gyro.open(port, baud)) return 0;

	Sleep(0);

	// 完了
	printf("OK!\n");

	return 1;
}

// --------------------------------------------------------------------------
// Gyro::getGyroAngle(引数なし)
// ジャイロセンサのデータを返します
// ジャイロ角度[deg]
// --------------------------------------------------------------------------
double Gyro_Serial::getGyroAngle(void)
{

	char str[32];

	static double last = muGetTickCount();

	if (muGetTickCount() - last > 50) {
		// ジャイロセンサにリクエストを送る
		gyro.send("b\n");

		// ジャイロセンサからデータを取得
		if (gyro.recv(str, 32) > 0) {
			// エラーでなければ代入
			sscanf(str, "%lf\r\n", &angle);
		}
		//last = muGetTickCount();
	}

	return muLimit2PI((angle + offset)*DEG_TO_RAD);
}

// --------------------------------------------------------------------------
// Gyro_Serial::calibrate(引数なし)
// 方位センサのキャリブレーション
// なし
// --------------------------------------------------------------------------
void Gyro_Serial::calibrate(int servo)
{
	if (servo == 1){
		//offset = angle;
	}
}

// --------------------------------------------------------------------------
// Gyro_Serial::finalize(引数なし)
// Gyroの終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Gyro_Serial::finalize(void)
{
	printf("Gyro...");

	// 閉じる
	gyro.close();

	printf("Closed.\n");
}