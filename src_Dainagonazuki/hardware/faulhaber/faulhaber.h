#ifndef __HEADER_FAULHABER__
#define __HEADER_FAULHABER__

#include <musashi.h>

// ホイール半径 [m]
const double WHEEL_RADIUS  = 0.057;

// 中心からホイールまでの長さ [m]
const double WHEEL_LENGTH  = 0.192;

// 速度[m/s] <-> 角速度 [rad/m]
const double V_TO_RPM = 60.0/(2.0 * M_PI);
const double RPM_TO_V = 1.0/V_TO_RPM;

// Faulhaberクラス
class Faulhaber {
public:
    // コンストラクタとデストラクタ
    Faulhaber();
    ~Faulhaber();

    // 初期化
    int initialize(void);

    // 終了
    void finalize(void);

    // 速度設定
    void setSpeed(double vx, double vy, double vr);

    // 速度取得
    int getSpeed(double &vx, double &vy, double &vr);

private:
    // 外部からアクセスできないメンバ
    MuCOM  motor[3];                            // COM
    int    servo;                               // サーボ状態
    double rx, ry, rr;                          // 速度
    int    port[3], baud[3];                    // ポート番号, ボーレート
    int    maxSpeed[3];                         // 最大速度
    //int    peacC[3], continuousC[3];            // PIゲイン
    int    pGain[3], iGain[3];                  // PIゲイン
    int    acceralation[3];                     // 加速度
    int    gearRatio[3];                        // ギヤ比
};

#endif