
#include ".\servo_sw_serial.h"
//#include	<stdlib.h>
#include <wii.h>

// --------------------------------------------------------------------------
// Servo_sw_Serial::Servo_sw_Serial()
// コンストラクタです。Servo_sw_Serialクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Servo_sw_Serial::Servo_sw_Serial(Config::Manager *pConfig) : MusashiPlayerBase(pConfig)
{
    // ポート
	port = pConfig->find_or_init("SERVO_SW_SERIAL", "PORT", 7, "");
	baud = pConfig->find_or_init("SERVO_SW_SERIAL", "BAUD", 9600, "");
}

// --------------------------------------------------------------------------
// Servo_sw_Serial::~Servo_sw_Serial()
// デストラクタです。Servo_sw_Serialクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Servo_sw_Serial::~Servo_sw_Serial()
{
}

// --------------------------------------------------------------------------
// Servo_sw_Serial::initialize(引数なし)
// 初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Servo_sw_Serial::initialize(void)
{
    printf("Init. Servo_sw...");

    // ポートを開く
    if (!servo_sw.open(port, baud)) return 0;

    // 完了
    printf("OK!\n");

    return 1;
}
// --------------------------------------------------------------------------
// Servo_sw_Serial::getswitch(引数無し)
// サーボのスイッチの読み取り
// 戻り値 ON:1 OFF:2
// --------------------------------------------------------------------------
int Servo_sw_Serial::getswitch(void)
{	
	char str[32];
	static double last = muGetTickCount();
	static int last_ret = 0;
	static double is_switch_on = 0;

	if (muGetTickCount() - last > 100.0) {
		last = muGetTickCount();

		// シリアルモジュールに文字を送る
		servo_sw.send("a");

		// ループバックが帰ってくればスイッチON
		if (servo_sw.recv(str, 32) > 0) {
			// エラーでなければ代入
			is_switch_on++;

			// 2回連続で受信成功したらスイッチON
			if (is_switch_on > 2){
				is_switch_on = 1;
				last_ret = 1;
			}
		}
		else{
			is_switch_on--;
			// 2回連続で受信失敗したらスイッチOFF
			if (is_switch_on < 0){
				is_switch_on = 0;
				last_ret = 0;
			}
		}
	}

	return last_ret;
}



// --------------------------------------------------------------------------
// Servo_sw_Serial::finalize(引数なし)
// 終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Servo_sw_Serial::finalize(void)
{
    printf("servo_sw...");

    //// フィンガーを閉じる
    //finger.send("C\n");
	//フィンガーの回転をやめる
    servo_sw.send("S\n");

    // ちょっと待つ
    Sleep(0);

    // 閉じる
    servo_sw.close();

    printf("Closed.\n");
}