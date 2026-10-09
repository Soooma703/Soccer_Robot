#ifndef __HEADER_KICKER__
#define __HEADER_KICKER__

#include <musashi.h>
#include "../clientBase/ClientBase.h"

// キック力
#define KICKER_MIN_POWER        (1)
#define KICKER_LOW_POWER        (2)
#define KICKER_MID_POWER        (3)
#define KICKER_HIGH_POWER       (4)
#define KICKER_MAX_POWER        (5)
#define KICEKR_SET_POWER        (6)

#define KICKER_FINGER_OPEN      (0x0010)    // 使わない
#define KICKER_FINGER_CLOSE     (0x0020)	// 使わない    // 使わない

// Kickerクラス
class Kicker : public ClientBase
{
public:
	// コンストラクタとデストラクタ
	Kicker(Config::Manager *pConfig);
	~Kicker();

	// 外部からアクセスできるメンバ
	int  initialize(void);                      // 初期化
	void activate(int power, int option = 0);   // キッカー作動
	void finalize(void);                        // 終了

};

#endif