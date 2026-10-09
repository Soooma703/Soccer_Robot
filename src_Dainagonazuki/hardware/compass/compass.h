#ifndef __HEADER_COMPASS__
#define __HEADER_COMPASS__

#include "../clientBase/ClientBase.h"
#include <musashi.h>

struct CompassData_t
{
	int rawX;
	int rawY;
};

// Compassクラス
class Compass : public ClientBase 
{
public:
    // コンストラクタとデストラクタ
    Compass(Config::Manager *pConfig);
    ~Compass();

    // 外部からアクセスできるメンバ
    int    initialize(void);                // 初期化
    double getAngle(void);                  // 方位の取得
    int    calibrate(void);                 // コンパス校正
    void   finalize(void);                  // 終了
	void   update_params(bool overwrite = false);

private:
    // 外部からアクセスできないメンバ
    //MuCOM  compass;                         // COM
    //int    port, baud;                      // ポート番号, ボーレート
    double angle;                           // コンパス角度
    int    rawX, rawY;                      // 生データ
    int    maxX, minX, maxY, minY, offset;  // 補正データ
};

#endif