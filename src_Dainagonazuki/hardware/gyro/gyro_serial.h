#ifndef __HEADER_GYRO_SERIAL__
#define __HEADER_GYRO_SERIAL__

#include <musashi.h>
#include "../../musashi_player_base.hpp"

// Gyroクラス
class Gyro_Serial : public MusashiPlayerBase {
public:
    // コンストラクタとデストラクタ
	Gyro_Serial(Config::Manager *pConfig);
    ~Gyro_Serial();

    // 外部からアクセスできるメンバ
    int    initialize(void);                // 初期化
    double getGyroAngle(void);              // 角度の取得
    void   calibrate(int servo);            // 0度校正
    void   finalize(void);                  // 終了

private:
    // 外部からアクセスできないメンバ
    MuCOM  gyro;                            // COM
    int    port, baud;                      // ポート番号, ボーレート
    double angle;                           // ジャイロ角度
	double raw;                             // 生データ
	double offset;                          // 補正データ
};

#endif