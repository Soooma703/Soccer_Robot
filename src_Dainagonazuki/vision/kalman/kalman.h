#ifndef __HEADER_KALMAN__
#define __HEADER_KALMAN__

#include <musashi.h>
#include "opencv2/opencv.hpp"

// Kalmanクラス
class Kalman {
public:
    // コンストラクタとデストラクタ
    Kalman();
    ~Kalman();

    // 外部からアクセスできるメンバ
    const float* predict(double x, double y);   // 予測
    void getState(double &x, double &y);        // 状態取得
    void setState(double  x, double  y);        // 状態設定

private:
    // 外部からアクセスできないメンバ
    CvKalman *kalman;
};

// Kalman3Dクラス
class Kalman3D {
public:
    // コンストラクタとデストラクタ
    Kalman3D();
    ~Kalman3D();

    // 外部からアクセスできるメンバ
    const float* predict(double x, double y, double z);
    void getState(double &x, double &y, double &z);
    void setState(double  x, double  y, double  z);

private:
    // 外部からアクセスできないメンバ
    CvKalman *kalman;
};


#endif