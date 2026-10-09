#include "./vision.h"

// --------------------------------------------------------------------------
// Vision::autoIris(引数なし)
// 明るさの自動調整
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::autoIris(void)
{
    //static double time;
    //const double target = 90;  // 目標値

    //// 0.1s毎に更新
    //if (muGetTickCount() - time > 100) {
    //    // マスク平均
    //    CvScalar gray = cvAvg(images.Y, images.mask);

    //    // 差分
    //    double sub = target - gray.val[0];

    //    // アイリス値とゲイン値を取得
    //    int iris = camera.getIris();
    //    int gain = camera.getGain();

    //    // 最大値・最小値を取得
    //    int min_iris, max_iris;
    //    int min_gain, max_gain;
    //    camera.getIrisRange(min_iris, max_iris);
    //    camera.getGainRange(min_gain, max_gain);

    //    // P制御
    //    const double kp = 0.5;
    //    iris += kp * sub;

    //    // アイリスが最大値に達したら
    //    if (iris >= max_iris) {
    //        if (gain < max_gain) {
    //            // ゲインを上げる
    //            gain++;

    //            // アイリスを下げる
    //            iris -= 1280;

    //            // ゲインを更新
    //            camera.setGain(gain);
    //        }
    //    }
    //    else {
    //        // アイリスが閾値未満なら
    //        if (iris < 2560) {
    //            if (gain > min_gain) {
    //                // ゲインを下げる
    //                gain--;

    //                // アイリスを上げる
    //                iris += 256;

    //                // ゲインを更新
    //                camera.setGain(gain);
    //            }
    //        }
    //    }

    //    // 値を設定
    //    camera.setIris(iris);
    //    time = muGetTickCount();
    //}
}

// --------------------------------------------------------------------------
// Vision::autoWhiteBalance(引数なし)
// ホワイトバランスの自動調整
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::autoWhiteBalance(void)
{
    //static double time;
    //const double target = 127;  // 目標値

    //// 1s毎に更新
    //if (muGetTickCount() - time > 1000) {
    //    // マスク平均
    //    CvScalar red = cvAvg(images.V, images.mask);
    //    CvScalar blue = cvAvg(images.U, images.mask);

    //    // 差分
    //    double sub_r = target - red.val[0];
    //    double sub_b = target - blue.val[0];

    //    // ホワイトバランス値を取得
    //    int wr, wb;
    //    camera.getWhiteBalance(wr, wb);

    //    // 最大値・最小値を取得
    //    int min_wb, max_wb;
    //    camera.getWhiteBalanceRange(min_wb, max_wb);

    //    // P制御
    //    const double kp = 0.5;
    //    wr += kp * sub_r;
    //    wb += kp * sub_b;

    //    // 正規化
    //    if (wr > max_wb || wb > max_wb) {
    //        int tmp = MAX(wr, wb);
    //        wr = wr * max_wb / tmp;
    //        wb = wb * max_wb / tmp;
    //    }

    //    // 値を設定
    //    camera.setWhiteBalance(wr, wb);
    //    time = muGetTickCount();
    //}
}