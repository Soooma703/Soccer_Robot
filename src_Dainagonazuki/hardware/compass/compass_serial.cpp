#include "./compass_serial.h"

// --------------------------------------------------------------------------
// Compass_Serial::Compass()
// コンストラクタです。Compass_Serialクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Compass_Serial::Compass_Serial(Config::Manager *pConfig) : MusashiPlayerBase(pConfig)
{
	// ポート
	port = 7;
	baud = 9600;

	// 補正データ
	maxX = 524;
	minX = -269;
	maxY = 496;
	minY = -488;
	offset = -28;

    // 生データ
    rawX = rawY = 0;
	angle = 0;
	update_params();
}

// --------------------------------------------------------------------------
// Compass_Serial::~Compass_Serial()
// デストラクタです。Compass_Serialクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Compass_Serial::~Compass_Serial()
{
}

void Compass_Serial::update_params(bool overwrite) {

	// ポート
	port = pConfig->find_or_init("COMPASS_SERIAL", "PORT", port, "", overwrite);
	baud = pConfig->find_or_init("COMPASS_SERIAL", "BAUD", baud, "", overwrite);

	// 補正データ
	maxX = pConfig->find_or_init("COMPASS_SERIAL", "MAX_X", maxX, "", overwrite);
	minX = pConfig->find_or_init("COMPASS_SERIAL", "MIN_X", minX, "", overwrite);
	maxY = pConfig->find_or_init("COMPASS_SERIAL", "MAX_Y", maxY, "", overwrite);
	minY = pConfig->find_or_init("COMPASS_SERIAL", "MIN_Y", minY, "", overwrite);
	offset = pConfig->find_or_init("COMPASS_SERIAL", "OFFSET", offset, "敵ゴールが「北」になるよう設定してください", overwrite);

}


// --------------------------------------------------------------------------
// Compass_Serial::initialize(引数なし)
// Compassの初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Compass_Serial::initialize(void)
{
    printf("Init. Compass...");

    // ポートを開く
    if (!compass.open(port, baud)) return 0;

    // 完了
    printf("OK!\n");

    return 1;
}

// --------------------------------------------------------------------------
// Compass_Serial::getAngle(引数なし)
// 方位センサのデータを返します
// コンパス角度[rad]
// --------------------------------------------------------------------------
double Compass_Serial::getAngle(void)
{
    char str[32];

	static double last_time = muGetTickCount();

	if (muGetTickCount() - last_time > 200) {

		// 方位センサにリクエストを送る
		compass.send("a\n");
		double start = muGetTickCount();

		while (muGetTickCount() - start < 50)
		{
			// 方位センサからデータを取得
			if (compass.recv(str, 32) > 0) {
				// エラーでなければ代入
				int x, y;
				if (sscanf(str, "%d,%d\r\n", &x, &y) > 0) {
					if (0 < abs(x) && abs(x) < 1024 && 0 < abs(y) && abs(y) < 1024) {
						rawX = -x;
						rawY = y;
					}
				}

				// 正規化
				int sub_x = abs(maxX - minX);
				int sub_y = abs(maxY - minY);
				double ave_x = (maxX + minX) / 2.0;
				double ave_y = (maxY + minY) / 2.0;

				// データに代入
				if (sub_x > 0 && sub_y > 0) {
					double vec_x = ((double)rawX - ave_x) / (double)sub_x;
					double vec_y = ((double)rawY - ave_y) / (double)sub_y;

					// 角度
					angle = muLimit2PI(atan2(vec_y, vec_x) - offset * DEG_TO_RAD);
				}

				last_time = muGetTickCount();
				break;
			}
		}
	}

    return angle;
}

// --------------------------------------------------------------------------
// Compass_Serial::calibrate(引数なし)
// 方位センサのキャリブレーション
// なし
// --------------------------------------------------------------------------
int Compass_Serial::calibrate(void)
{
    // 自動リセット
    static double last = 0;
    if ((muGetTickCount() - last) > 1000)  {
        maxX = maxY = rawX;
        minX = minY = rawY;
    }
    last = muGetTickCount();

    // 最大値・最小値を求める
    if (maxX < rawX) maxX = rawX;
    if (minX > rawX) minX = rawX;
    if (maxY < rawY) maxY = rawY;
    if (minY > rawY) minY = rawY;

    // オフセット角度
    double offset_x = (maxX + minX) / 2.0;
    double offset_y = (maxY + minY) / 2.0;
    offset = (int)(atan2(rawY - offset_y, rawX - offset_x) * RAD_TO_DEG);

    return 1;
}

// --------------------------------------------------------------------------
// Compass_Serial::finalize(引数なし)
// Compassの終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Compass_Serial::finalize(void)
{
    printf("Compass...");

    // 閉じる
    compass.close();

	printf("Closed.\n");

	int changed = 0;

	// 補正値が変更されたかチェック
	if (maxX != pConfig->getInt("COMPASS_SERIAL", "MAX_X"))  changed = 1;
	if (minX != pConfig->getInt("COMPASS_SERIAL", "MIN_X"))  changed = 1;
	if (maxY != pConfig->getInt("COMPASS_SERIAL", "MAX_Y"))  changed = 1;
	if (minY != pConfig->getInt("COMPASS_SERIAL", "MIN_Y"))  changed = 1;
	if (offset != pConfig->getInt("COMPASS_SERIAL", "OFFSET")) changed = 1;

	// 補正値を保存
	if (changed) {
		if (MessageBox(NULL, "コンパスのパラメータが変更されています\n変更を保存しますか？", "保存確認", MB_YESNO | MB_ICONWARNING | MB_TOPMOST) == IDYES) {
			update_params(true);
		}
	}

}