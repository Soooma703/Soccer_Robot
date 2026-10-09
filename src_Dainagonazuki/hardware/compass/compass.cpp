#include "./compass.h"

// --------------------------------------------------------------------------
// Compass::Compass()
// コンストラクタです。Compassクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Compass::Compass(Config::Manager *pConfig) : ClientBase(pConfig)
{
	// IP, ポート
	ip = "172.16.44.100";
	port = 12348;

	// 補正データ
	maxX = 524;
	minX = -269;
	maxY = 496;
	minY = -488;
	offset = -28;

	update_params();

	// 生データ
	rawX = rawY = 0;

	setup();		//winsock初期化
}

Compass::~Compass()
{
	int changed = 0;

	// 補正値が変更されたかチェック
	if (maxX != pConfig->getInt("COMPASS_ETHERNET", "MAX_X"))  changed = 1;
	if (minX != pConfig->getInt("COMPASS_ETHERNET", "MIN_X"))  changed = 1;
	if (maxY != pConfig->getInt("COMPASS_ETHERNET", "MAX_Y"))  changed = 1;
	if (minY != pConfig->getInt("COMPASS_ETHERNET", "MIN_Y"))  changed = 1;
	if (offset != pConfig->getInt("COMPASS_ETHERNET", "OFFSET")) changed = 1;

	// 補正値を保存
	if (changed) {
		if (MessageBox(NULL, "コンパスのパラメータが変更されています\n変更を保存しますか？", "保存確認", MB_YESNO | MB_ICONWARNING | MB_TOPMOST) == IDYES) {
			update_params(true);
		}
	}
}

void Compass::update_params(bool overwrite) {

	// ポート
	ip = pConfig->find_or_init("COMPASS_ETHERNET", "IP", ip, "", overwrite);
	port = pConfig->find_or_init("COMPASS_ETHERNET", "PORT", port, "", overwrite);

	// 補正データ
	maxX = pConfig->find_or_init("COMPASS_ETHERNET", "MAX_X", maxX, "", overwrite);
	minX = pConfig->find_or_init("COMPASS_ETHERNET", "MIN_X", minX, "", overwrite);
	maxY = pConfig->find_or_init("COMPASS_ETHERNET", "MAX_Y", maxY, "", overwrite);
	minY = pConfig->find_or_init("COMPASS_ETHERNET", "MIN_Y", minY, "", overwrite);
	offset = pConfig->find_or_init("COMPASS_ETHERNET", "OFFSET", offset, "敵ゴールが「北」になるよう設定してください", overwrite);

}

// --------------------------------------------------------------------------
// Compass::initialize(引数なし)
// Compassの初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Compass::initialize(void)
{
	printf("Init. Compass...");
	printf("  %s:%d ", ip.c_str(), port);

	//サーバへ接続処理
	if (!Connect())	return 0;

	// 完了
	printf("OK!\n");
	return 1;
}

// --------------------------------------------------------------------------
// Compass::getAngle(引数なし)
// 方位センサのデータを返します
// コンパス角度[rad]
// --------------------------------------------------------------------------
double Compass::getAngle(void)
{
	static double last_time = 0;
	static double last_angle = 0.0f;
	double angle= 0.0;

	if (muGetTickCount() - last_time > 50) {
		//raspi Compassサーバへリクエスト
		char send[1] = { 'a' };
		Send(send, 1);

		CompassData_t data;
		int ret = Recv((char*)&data, sizeof(CompassData_t));
		if (ret == 0) {
			//方位角計算
			if (0 < abs(data.rawX) && abs(data.rawX) < 1024 && 0 < abs(data.rawY) && abs(data.rawY) < 1024) {
				rawX = -data.rawX;
				rawY = data.rawY;
			}

			// 正規化
			int sub_x = abs(maxX - minX);
			int sub_y = abs(maxY - minY);
			double ave_x = (maxX + minX) / 2.0;
			double ave_y = (maxY + minY) / 2.0;

			// データに代入
//			for (int i = 0; i < 20; i++) printf("%d, %d, %d : %d, %d, %d\n", maxX, minX, rawX, maxY, minY, rawY);

			if (sub_x > 0 && sub_y > 0) {
				double vec_x = ((double)rawX - ave_x) / (double)sub_x;
				double vec_y = ((double)rawY - ave_y) / (double)sub_y;

				// 角度
				angle = muLimit2PI(atan2(vec_y, vec_x) - offset * DEG_TO_RAD);
			//	printf("%f\n", angle);
			}
		}

		last_angle = angle;
		last_time = muGetTickCount();
		return angle;
	}
	return last_angle;

}

// --------------------------------------------------------------------------
// Compass::calibrate(引数なし)
// 方位センサのキャリブレーション
// なし
// --------------------------------------------------------------------------
int Compass::calibrate(void)
{
	// 自動リセット
	static double last = 0;
	if ((muGetTickCount() - last) > 1000) {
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
// Compass::finalize(引数なし)
// Compassの終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Compass::finalize(void)
{
	printf("Compass...");

	// 閉じる
	//compass.close();
	Logout();

	printf("Closed.\n");
}