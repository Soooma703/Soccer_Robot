#include "./kalman.h"

// --------------------------------------------------------------------------
// Kalman::Kalman()
// コンストラクタです。Kalmanクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Kalman::Kalman()
{
    // カルマンフィルタを生成
    kalman = cvCreateKalman(4, 2);

    // 行列を設定
    cvSetIdentity(kalman->measurement_matrix, cvRealScalar(1.0));
    cvSetIdentity(kalman->process_noise_cov, cvRealScalar(1e-5));
    cvSetIdentity(kalman->measurement_noise_cov, cvRealScalar(1e-3));
    cvSetIdentity(kalman->error_cov_post, cvRealScalar(1.0));

    // 状態のダイナミクスを指定する(単位行列にするとランダムウォーク)
    kalman->DynamMatr[0]  = 1.0; kalman->DynamMatr[1]  = 0.0; kalman->DynamMatr[2]  = 1.0; kalman->DynamMatr[3]  = 0.0; 
    kalman->DynamMatr[4]  = 0.0; kalman->DynamMatr[5]  = 1.0; kalman->DynamMatr[6]  = 0.0; kalman->DynamMatr[7]  = 1.0; 
    kalman->DynamMatr[8]  = 0.0; kalman->DynamMatr[9]  = 0.0; kalman->DynamMatr[10] = 1.0; kalman->DynamMatr[11] = 0.0; 
    kalman->DynamMatr[12] = 0.0; kalman->DynamMatr[13] = 0.0; kalman->DynamMatr[14] = 0.0; kalman->DynamMatr[15] = 1.0; 
}

// --------------------------------------------------------------------------
// Kalman::~Kalman()
// デストラクタです。Kalmanクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Kalman::~Kalman()
{
    cvReleaseKalman(&kalman);
}

// --------------------------------------------------------------------------
// Kalman::predict(測定値X, 測定値Y)
// カルマンフィルタによる予測
// 戻り値 予測ベクトル
// --------------------------------------------------------------------------
const float* Kalman::predict(double x, double y)
{
    // 観測ベクトル生成
    float m[] = {(float)x, (float)y};
    CvMat measurement = cvMat(2, 1, CV_32FC1, m);

    // 予測
    const CvMat* prediction = cvKalmanPredict(kalman);

    // 測定値よりカルマンフィルタ状態を修正
    const CvMat* correction = cvKalmanCorrect(kalman, &measurement);

    return correction->data.fl;
}

// --------------------------------------------------------------------------
// Kalman::getState(測定値X, 測定値Y)
// カルマンフィルタの状態を取得
// 戻り値 なし
// --------------------------------------------------------------------------
void Kalman::getState(double &x, double &y)
{
    // コピー
    x = kalman->state_pre->data.fl[0];
    y = kalman->state_pre->data.fl[1];
}

// --------------------------------------------------------------------------
// Kalman::setState(測定値X, 測定値Y)
// カルマンフィルタの状態を設定
// 戻り値 なし
// --------------------------------------------------------------------------
void Kalman::setState(double x, double y)
{
    // 初期化
    cvZero(kalman->state_post);
    kalman->state_post->data.fl[0] = (float)x;
    kalman->state_post->data.fl[1] = (float)y;
}

// --------------------------------------------------------------------------
// Kalman3D::Kalman3D()
// コンストラクタです。Kalman3Dクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Kalman3D::Kalman3D()
{
    // カルマンフィルタを生成
    kalman = cvCreateKalman(6, 3);

    // 行列を設定
    cvSetIdentity(kalman->measurement_matrix, cvRealScalar(1.0));
    cvSetIdentity(kalman->process_noise_cov, cvRealScalar(1e-5));
	cvSetIdentity(kalman->measurement_noise_cov, cvRealScalar(1e-3));
    cvSetIdentity(kalman->error_cov_post, cvRealScalar(1.0));

    // 状態のダイナミクスを指定する(単位行列にするとランダムウォーク)
    kalman->DynamMatr[0]  = 1.0; kalman->DynamMatr[1]  = 0.0; kalman->DynamMatr[2]  = 0.0; kalman->DynamMatr[3]  = 1.0; kalman->DynamMatr[4]  = 0.0; kalman->DynamMatr[5]  = 0.0;
    kalman->DynamMatr[6]  = 0.0; kalman->DynamMatr[7]  = 1.0; kalman->DynamMatr[8]  = 0.0; kalman->DynamMatr[9]  = 0.0; kalman->DynamMatr[10] = 1.0; kalman->DynamMatr[11] = 0.0;
    kalman->DynamMatr[12] = 0.0; kalman->DynamMatr[13] = 0.0; kalman->DynamMatr[14] = 1.0; kalman->DynamMatr[15] = 0.0; kalman->DynamMatr[16] = 0.0; kalman->DynamMatr[17] = 1.0;
    kalman->DynamMatr[18] = 0.0; kalman->DynamMatr[19] = 0.0; kalman->DynamMatr[20] = 0.0; kalman->DynamMatr[21] = 1.0; kalman->DynamMatr[22] = 0.0; kalman->DynamMatr[23] = 0.0;
    kalman->DynamMatr[24] = 0.0; kalman->DynamMatr[25] = 0.0; kalman->DynamMatr[26] = 0.0; kalman->DynamMatr[27] = 0.0; kalman->DynamMatr[28] = 1.0; kalman->DynamMatr[29] = 0.0;
    kalman->DynamMatr[30] = 0.0; kalman->DynamMatr[31] = 0.0; kalman->DynamMatr[32] = 0.0; kalman->DynamMatr[33] = 0.0; kalman->DynamMatr[34] = 0.0; kalman->DynamMatr[35] = 1.0;
}

// --------------------------------------------------------------------------
// Kalman3D::~Kalman3D()
// デストラクタです。Kalman3Dクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Kalman3D::~Kalman3D()
{
    cvReleaseKalman(&kalman);
}

// --------------------------------------------------------------------------
// Kalman3D::predict(測定値X, 測定値Y, 測定値Z)
// カルマンフィルタによる予測
// 戻り値 予測ベクトル
// --------------------------------------------------------------------------
const float* Kalman3D::predict(double x, double y, double z)
{
    // 観測ベクトル生成
    float m[] = {(float)x, (float)y, (float)z};
    CvMat measurement = cvMat(3, 1, CV_32FC1, m);

    // 予測
    const CvMat* prediction = cvKalmanPredict(kalman);

    // 測定値よりカルマンフィルタ状態を修正
    const CvMat* correction = cvKalmanCorrect(kalman, &measurement);

    return correction->data.fl;
}

// --------------------------------------------------------------------------
// Kalman3D::getState(測定値X, 測定値Y, 測定値Z)
// カルマンフィルタの状態を取得
// 戻り値 なし
// --------------------------------------------------------------------------
void Kalman3D::getState(double &x, double &y, double &z)
{
    // コピー
    x = kalman->state_pre->data.fl[0];
    y = kalman->state_pre->data.fl[1];
    z = kalman->state_pre->data.fl[2];
}

// --------------------------------------------------------------------------
// Kalman3D::setState(測定値X, 測定値Y, 測定値Z)
// カルマンフィルタの状態を設定
// 戻り値 なし
// --------------------------------------------------------------------------
void Kalman3D::setState(double x, double y, double z)
{
    // 初期化
    cvZero(kalman->state_post);
    kalman->state_post->data.fl[0] = (float)x;
    kalman->state_post->data.fl[1] = (float)y;
    kalman->state_post->data.fl[2] = (float)z;
}