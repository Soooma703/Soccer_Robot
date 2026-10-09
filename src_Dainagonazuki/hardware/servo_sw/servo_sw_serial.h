#ifndef __HEADER_SERVO_SW_SERIAL__
#define __HEADER_SERVO_SW_SERIAL__

#include <musashi.h>
#include "../../musashi_player_base.hpp"

// Fingerクラス
class Servo_sw_Serial : public MusashiPlayerBase {
public:
    // コンストラクタとデストラクタ
	Servo_sw_Serial(Config::Manager *pConfig);
	~Servo_sw_Serial();

    // 外部からアクセスできるメンバ
    int  initialize(void);              // 初期化
	int getswitch(void);				// サーボスイッチの読み取り
    void finalize(void);                // 終了

private:
    // 外部からアクセスできないメンバ
    MuCOM servo_sw;                       // COM
    int   port, baud;                   // ポート番号, ボーレート
};

#endif