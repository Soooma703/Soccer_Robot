#include "./condensation.h"

// --------------------------------------------------------------------------
// ConDensation::ConDensation()
// コンストラクタです。ConDensationクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
ConDensation::ConDensation()
{
    // パーティクルフィルタを生成する
    con = cvCreateConDensation(3, 0, PARTICLE_NUM);
    
    // 状態ベクトル各次元の取りうる最小値/最大値を指定する
    lowerBound = cvCreateMat(3, 1, CV_32FC1);
    upperBound = cvCreateMat(3, 1, CV_32FC1);
    cvmSet(lowerBound, 0, 0, 0.0);
    cvmSet(lowerBound, 1, 0, 0.0);
    cvmSet(lowerBound, 2, 0, -M_PI);
    cvmSet(upperBound, 0, 0, IMAGE_WIDTH);
    cvmSet(upperBound, 1, 0, IMAGE_WIDTH);
    cvmSet(upperBound, 2, 0, M_PI);
    
    // 状態ベクトルのダイナミクスを指定する(単位行列にするとランダムウォーク)
    con->DynamMatr[0] = 1.0;    con->DynamMatr[1] = 0.0;    con->DynamMatr[2] = 0.0;
    con->DynamMatr[3] = 0.0;    con->DynamMatr[4] = 1.0;    con->DynamMatr[5] = 0.0;
    con->DynamMatr[6] = 0.0;    con->DynamMatr[7] = 0.0;    con->DynamMatr[8] = 1.0;

    // 初期化
    reset();
}

// --------------------------------------------------------------------------
// ConDensation::~ConDensation()
// デストラクタです。ConDensationクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
ConDensation::~ConDensation()
{
    cvReleaseMat(&lowerBound);
    cvReleaseMat(&upperBound);
    cvReleaseConDensation(&con);
}

// --------------------------------------------------------------------------
// ConDensation::estimate(X座標, Y座標, 角度θ)
// パーティクルを更新し推定値を求める
// 戻り値 尤度
// --------------------------------------------------------------------------
double ConDensation::estimate(double &x, double &y, double &angle)
{
    double sumX = 0, sumY = 0, sumR = 0, sumConf = 0, maxConf = 0;

    // 重み付き平均
    for (int i = 0; i < con->SamplesNum; i++) {
        sumX += con->flConfidence[i] * con->flSamples[i][0];
        sumY += con->flConfidence[i] * con->flSamples[i][1];
        sumR += con->flConfidence[i] * con->flSamples[i][2];
        sumConf += con->flConfidence[i];
        if (maxConf < con->flConfidence[i]) maxConf = con->flConfidence[i];
    }

    // 推定値を代入
    x = sumX / sumConf;
    y = sumY / sumConf;
    angle = sumR / sumConf;

    // 次のモデルの状態を推定する
    cvConDensUpdateByTime(con);

    return maxConf;
}

// --------------------------------------------------------------------------
// ConDensation::show(画像)
// パーティクルの表示
// 戻り値 なし
// --------------------------------------------------------------------------
void ConDensation::show(IplImage *image)
{
    // パーティクル表示
    for (int i = 0; i < con->SamplesNum; i++) {
        CvPoint pos = cvPoint((int)con->flSamples[i][0], (int)con->flSamples[i][1]);
        CvPoint dir = cvPoint((int)(pos.x -  5.0 * sin(con->flSamples[i][2])), (int)(pos.y - 5.0 * cos(con->flSamples[i][2])));
        cvCircle(image, pos, 3, CV_RGB(0,128,con->flConfidence[i]*255));
        cvLine(image, pos, dir, CV_RGB(0,128,con->flConfidence[i]*255));
    }
}

// --------------------------------------------------------------------------
// ConDensation::spread(拡散係数)
// パーティクルの拡散
// 戻り値 なし
// --------------------------------------------------------------------------
void ConDensation::spread(double k)
{
    // X,Y座標
    cvRandInit(&(con->RandS[0]), -k, k, (int)cvGetTickCount());
    cvRandInit(&(con->RandS[1]), -k, k, (int)cvGetTickCount());

    // 角度
    k *= 0.1;
    if (k > M_PI/6.0) k = M_PI/6.0;
    cvRandInit(&(con->RandS[2]), -k, k, (int)cvGetTickCount());
}

// --------------------------------------------------------------------------
// ConDensation::reset(引数なし)
// パーティクルのリセット
// 戻り値 なし
// --------------------------------------------------------------------------
void ConDensation::reset(void)
{
    // Condensation構造体の初期化
    cvConDensInitSampleSet(con, lowerBound, upperBound);

    // ノイズパラメータを再設定
    spread(1.0);
}

// --------------------------------------------------------------------------
// ConDensation::reset(引数なし)
// パーティクルのリセット
// 戻り値 なし
// --------------------------------------------------------------------------
void ConDensation::reset(int x, int y, double r, int width)
{
    // Condensation構造体の初期化
    cvConDensInitSampleSet(con, lowerBound, upperBound);

    // リスタートポイント用
    cvRandInit(&(con->RandS[0]), x - width, x + width, (int)cvGetTickCount());
    cvRandInit(&(con->RandS[1]), y - width, y + width, (int)cvGetTickCount());
    cvRandInit(&(con->RandS[2]), -r - 0.1, r + 0.1, (int)cvGetTickCount());
    for (int i = 0; i < con->SamplesNum; i++) {
       for(int j = 0; j < con->DP; j++) cvbRand(con->RandS + j, con->flSamples[i] + j, 1);
    }

    // ノイズパラメータを再設定
    spread(1.0);
}

// --------------------------------------------------------------------------
// ConDensation::reset(引数なし)
// パーティクルのリセット
// 戻り値 なし
// --------------------------------------------------------------------------
void ConDensation::reset2(int x1, int y1, double r1, int x2, int y2, double r2, int width)
{
    // Condensation構造体の初期化
    cvConDensInitSampleSet(con, lowerBound, upperBound);

    // リスタートポイント用
    cvRandInit(&(con->RandS[0]), x1 - width, x1 + width, (int)cvGetTickCount());
    cvRandInit(&(con->RandS[1]), y1 - width, y1 + width, (int)cvGetTickCount());
    cvRandInit(&(con->RandS[2]), -r1 - 0.1, r1 + 0.1, (int)cvGetTickCount());
    for (int i = 0; i < con->SamplesNum/2; i++) {
       for(int j = 0; j < con->DP; j++) cvbRand(con->RandS + j, con->flSamples[i] + j, 1);
    }
    cvRandInit(&(con->RandS[0]), x2 - width, x2 + width, (int)cvGetTickCount());
    cvRandInit(&(con->RandS[1]), y2 - width, y2 + width, (int)cvGetTickCount());
    cvRandInit(&(con->RandS[2]), -r2 - 0.1, r2 + 0.1, (int)cvGetTickCount());
    for (int i = con->SamplesNum/2; i < con->SamplesNum; i++) {
       for(int j = 0; j < con->DP; j++) cvbRand(con->RandS + j, con->flSamples[i] + j, 1);
    }

    // ノイズパラメータを再設定
    spread(1.0);
}