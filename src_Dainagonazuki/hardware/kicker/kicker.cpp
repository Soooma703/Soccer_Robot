#include <wii.h>
#include "./kicker.h"

// --------------------------------------------------------------------------
// Kicker::Kicker()
// コンストラクタです。Kickerクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Kicker::Kicker(Config::Manager *pConfig) : ClientBase(pConfig)
{
	// IP, ポート
	ip = "172.16.44.100";
	port = 12345;
	// Configからロード
	ip = pConfig->find_or_init("KICKER_ETHERNET", "IP", ip, "");
	port = pConfig->find_or_init("KICKER_ETHERNET", "PORT", port, "");

	setup();		//winsock初期化
}

// --------------------------------------------------------------------------
// Kicker::~Kicker()
// デストラクタです。Kickerクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Kicker::~Kicker()
{
}

// --------------------------------------------------------------------------
// Kicker::initialize(引数なし)
// 初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Kicker::initialize(void)
{
	printf("Init. Kicker...");
	printf("  %s:%d ", ip.c_str(), port);

	//サーバへ接続処理
	if (!Connect())	return 0;

	// 完了
	printf("OK!\n");

	return 1;
}

// --------------------------------------------------------------------------
// Kicker::activate(キック力, オプション)
// キッカーを動作させる
// 戻り値 なし
// --------------------------------------------------------------------------
void Kicker::activate(int power, int option)
{
	// 最大値制限
	if (power > KICKER_MAX_POWER) power = KICKER_MAX_POWER;
	if (power < 0) power = 0;

	// キック優先
	if (power > 0) {
		// キック力に応じて指令を変更
		if (power >= KICKER_MAX_POWER) {
			Send("K", 1);
			WiiRumble(500);
		}
		else if (power >= KICKER_HIGH_POWER) {
			Send("H", 1);
			WiiRumble(400);
		}
		else if (power >= KICKER_MID_POWER) {
			Send("M", 1);
			WiiRumble(400);
		}
		else if (power >= KICKER_LOW_POWER) {
			Send("L", 1);
			WiiRumble(300);
		}
		else if (power >= KICKER_MIN_POWER) {
			Send("P", 1);
			WiiRumble(200);
		}
		else if (power >= KICEKR_SET_POWER) {
			Send("Z", 1);
			WiiRumble(200);
		}
	}
}

// --------------------------------------------------------------------------
// Kicker::finalize(引数なし)
// 終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Kicker::finalize(void)
{
	printf("Kicker...");

	//ログアウトコードの送信
	Send("e", 1);

	//ログアウト
	Logout();

	// ちょっと待つ
	Sleep(100);

	printf("Closed.\n");
}