#ifndef __HEADER_KICKER_SERIAL__
#define __HEADER_KICKER_SERIAL__

#include <musashi.h>
#include "../../musashi_player_base.hpp"

// キック力
#define KICKER_MIN_POWER        (1)
#define KICKER_LOW_POWER        (2)
#define KICKER_MID_POWER        (3)
#define KICKER_HIGH_POWER       (4)
#define KICKER_MAX_POWER        (5)
#define KICEKR_SET_POWER        (6)

// キッカーオプション
#define KICKER_VERY_LOW			(0x0001)
#define KICKER_LOW				(0x0002)
#define KICKER_MID				(0x0003)
#define KICKER_HIGH				(0x0004)
#define KICKER_VERY_HIGH		(0x0005)
#define KICKER_MAX_HIGH		    (0x0008)
#define KICKER_GROUNDER			(0x0006)
#define KICKER_MOVING			(0x0007)
#define KICKER_FINGER_OPEN      (0x0010)    // 使わない
#define KICKER_FINGER_CLOSE     (0x0020)	// 使わない    // 使わない

// Kickerクラス
class Kicker_Serial : public MusashiPlayerBase {
public:
	// コンストラクタとデストラクタ
	Kicker_Serial(Config::Manager *pConfig);
	~Kicker_Serial();

	// 外部からアクセスできるメンバ
	int  initialize(void);                      // 初期化
	void activate(int power, int option = 0);   // キッカー作動
	void finalize(void);                        // 終了

private:
	// 外部からアクセスできないメンバ
	MuCOM kicker;                               // COM
	int   port, baud;                           // ポート番号, ボーレート
};

// VariableKickerクラス
//class VariableKicker {
//public:
//	// コンストラクタとデストラクタ
//	VariableKicker();
//	~VariableKicker();
//
//	// 外部からアクセスできるメンバ
//	int  initialize(void);                      // 初期化
//	int   set(int height, int option = 0);   // 作動
//	void finalize(void);                        // 終了
//
//private:
//	// 外部からアクセスできないメンバ
//	MuCOM variablekicker;                               // COM
//	int   port, baud;                           // ポート番号, ボーレート
//};

#endif