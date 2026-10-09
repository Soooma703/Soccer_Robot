#ifndef __HEADER_BALLSENSOR_SERIAL__
#define __HEADER_BALLSENSOR_SERIAL__

#include <musashi.h>
#include "../../musashi_player_base.hpp"

// ボールセンサとバリアブルキッカー用クラス
class BSensor_VKicker_Serial : public MusashiPlayerBase {
public:
    // コンストラクタとデストラクタ
	BSensor_VKicker_Serial(Config::Manager *pConfig);
	~BSensor_VKicker_Serial();

    // 外部からアクセスできるメンバ
    int    initialize(void);                  // 初期化
    int    getDistance(void);                 // 距離の取得
	int    set(int height, int option = 0);   // キッカー高さセット
    void   finalize(void);                    // 終了

private:
    // 外部からアクセスできないメンバ
    MuCOM  bsensor_vkicker;                   // COM
    int    port, baud;                        // ポート番号, ボーレート
};

#endif