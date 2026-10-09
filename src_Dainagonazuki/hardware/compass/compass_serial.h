#ifndef __HEADER_COMPASS_SERIAL__
#define __HEADER_COMPASS_SERIAL__

#include <musashi.h>
#include "../../musashi_player_base.hpp"

// Compass_Serialクラス
class Compass_Serial : public MusashiPlayerBase {
public:
    // コンストラクタとデストラクタ
	Compass_Serial(Config::Manager *pConfig);
    ~Compass_Serial();

    // 外部からアクセスできるメンバ
    int    initialize(void);                // 初期化
    double getAngle(void);                  // 方位の取得
    int    calibrate(void);                 // コンパス校正
    void   finalize(void);                  // 終了
	void   update_params(bool overwrite = false);

private:
    // 外部からアクセスできないメンバ
	MuCOM  compass;                         // COM
    int    port, baud;                      // ポート番号, ボーレート
    double angle;                           // コンパス角度
    int    rawX, rawY;                      // 生データ
    int    maxX, minX, maxY, minY, offset;  // 補正データ
};

#endif