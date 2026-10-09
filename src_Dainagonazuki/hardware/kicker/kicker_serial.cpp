#include <wii.h>
#include "./kicker_serial.h"

// --------------------------------------------------------------------------
// Kicker_Serial::Kicker_Serial()
// コンストラクタです。Kickerクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Kicker_Serial::Kicker_Serial(Config::Manager *pConfig) : MusashiPlayerBase(pConfig)
{
	port = pConfig->find_or_init("KICKER_SERIAL", "PORT", 9, "");
	baud = pConfig->find_or_init("KICKER_SERIAL", "BAUD", 9600, "");
}

// --------------------------------------------------------------------------
// Kicker_Serial::~Kicker_Serial()
// デストラクタです。Kickerクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Kicker_Serial::~Kicker_Serial()
{
}

// --------------------------------------------------------------------------
// Kicker_Serial::initialize(引数なし)
// 初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Kicker_Serial::initialize(void)
{
    printf("Init. Kicker...");

    // ポートを開く
    if (!kicker.open(port, baud)) return 0;

    // 完了
    printf("OK!\n");

    return 1;
}

// --------------------------------------------------------------------------
// Kicker_Serial::activate(キック力, オプション)
// キッカーを動作させる
// 戻り値 なし
// --------------------------------------------------------------------------
void Kicker_Serial::activate(int power, int option)
{
    // 最大値制限
    if (power > KICKER_MAX_POWER) power = KICKER_MAX_POWER;
    if (power < 0) power = 0;

    // キック優先
    if (power > 0) {
        // キック力に応じて指令を変更
        if (power >= KICKER_MAX_POWER) {
            kicker.send("K\n");
            WiiRumble(500);
        }
        else if (power >= KICKER_HIGH_POWER) {
            kicker.send("H\n");
            WiiRumble(400);
        }
        else if (power >= KICKER_MID_POWER) {
            kicker.send("M\n");
            WiiRumble(400);
        }
        else if (power >= KICKER_LOW_POWER) {
            kicker.send("L\n");
            WiiRumble(300);
        }
        else if (power >= KICKER_MIN_POWER) {
            kicker.send("P\n");
            WiiRumble(200);
        }
		else if (power >= KICEKR_SET_POWER){
			kicker.send("Z\n");
			WiiRumble(200);
		}
    }
    //else {
    //    if (option & KICKER_FINGER_CLOSE) kicker.send("C\n");
    //    if (option & KICKER_FINGER_OPEN)  kicker.send("O\n");
    //}

    //if (op & KICKER_MAX_POWER) {
    //    kicker.send("K\n");
    //    WiiRumble(500);
    //}
    //else if (op & KICKER_MID_POWER) {
    //    kicker.send("M\n");
    //    WiiRumble(400);
    //}
    //else if (op & KICKER_MIN_POWER) {
    //    kicker.send("P\n");
    //    WiiRumble(200);
    //}
    //else {
    //    if (op & KICKER_FINGER_CLOSE) kicker.send("C\n");
    //    if (op & KICKER_FINGER_OPEN)  kicker.send("O\n");
    //}
}

// --------------------------------------------------------------------------
// Kicker_Serial::finalize(引数なし)
// 終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Kicker_Serial::finalize(void)
{
    printf("Kicker...");

    // フィンガーを閉じる
    kicker.send("C\n");

    // ちょっと待つ
    Sleep(0);

    // 閉じる
    kicker.close();

    printf("Closed.\n");
}