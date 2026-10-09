#include "./vision.h"

// --------------------------------------------------------------------------
// Vision::saveMask(ファイル名)
// マスク画像(.bmp)を生成
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::saveMask(const char *filename)
{
    const int radius1 = (int)(MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.25);
    const int radius2 = (int)(MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 1.00);

    // マスク画像
    IplImage *cvMaskBmp = cvCreateImage(images.size, IPL_DEPTH_8U, 1);
    cvSetZero(cvMaskBmp);

    // 書き込み
    cvCircle(cvMaskBmp, images.center, radius2, cvScalarAll(255), CV_FILLED);
    cvCircle(cvMaskBmp, images.center, radius1, cvScalarAll(0),   CV_FILLED);

    // 画像を保存
    int ret = cvSaveImage(filename, cvMaskBmp);

    // メモリを解放
    cvReleaseImage(&cvMaskBmp);

    return ret;
}

// --------------------------------------------------------------------------
// Vision::loadMask(ファイル名)
// マスク画像(.bmp)の読み込み
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::loadMask(const char *filename)
{
    // ファイルが無ければ生成
    if (!muFileExist(filename)) saveMask(filename);

    // 読み込み
    if (!(images.mask = cvLoadImage(filename, 0))) {
        muError("マスク画像の読み込みに失敗しました");
        return 0;
    }

    return 1;
}