#ifndef __HEADER_CONDENSATION__
#define __HEADER_CONDENSATION__

#include "opencv/cv.h"
#include "opencv/highgui.h"
#include "opencv/cvaux.h"
#include "../images/images.h"
#include <musashi.h>

// パーティクルの数
#define PARTICLE_NUM    (256)

// ConDensationクラス
class ConDensation {
public:
    // コンストラクタとデストラクタ
    ConDensation();
    ~ConDensation();

    // 外部からアクセスできるメンバ
    double estimate(double &x, double &y, double &angle);
    void spread(double k);
    void reset(void);
    void reset(int x, int y, double r, int width);
    void reset2(int x1, int y1, double r1, int x2, int y2, double r2, int width);

    // パーティクル表示
    void show(IplImage *image);

    // キャスト
    operator CvConDensation*() const {return con;}

private:
    // 外部からアクセスできないメンバ
    CvConDensation *con;
    CvMat *lowerBound, *upperBound;
};

#endif