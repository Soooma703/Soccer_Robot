#include ".\vision.h"

// --------------------------------------------------------------------------
// Vision::trainSVM(Y, U, V, YUV平均, クラス)
// 各クラスのYUV値をSVMに学習させる
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
void Vision::trainSVM(uchar h, uchar s, uchar v, int color)
{
    //char filename[256];
    //CvFileStorage *file;

    //// チェック
    //switch (abs(color)) {
    //    case 1:
    //        sprintf(filename, FILE_SVM_YELLOW);
    //        break;
    //    case 2:
    //        sprintf(filename, FILE_SVM_GREEN);
    //        break;
    //    case 3:
    //        sprintf(filename, FILE_SVM_WHITE);
    //        break;
    //    case 4:
    //        sprintf(filename, FILE_SVM_BLACK);
    //        break;
    //    default:
    //        break;
    //}

    //// 開く
    //file = cvOpenFileStorage(filename, 0, CV_STORAGE_READ);

    //// ファイルがなければ生成
    //if (!file) {
    //    file = cvOpenFileStorage(filename, 0, CV_STORAGE_WRITE);
    //    char tmp1[] = {h, s, v};
    //    CvMat sample = cvMat(1, 3, CV_8UC1, tmp1);
    //    cvWrite(file, "SAMPLE", &sample);
    //    char tmp2[] = {(color > 0)};
    //    CvMat result = cvMat(1, 1, CV_8UC1, tmp2);
    //    cvWrite(file, "RESULT", &result);
    //}

    //// 閉じる
    //cvReleaseFileStorage(&file);

    //// 開く
    //file = cvOpenFileStorage(filename, 0, CV_STORAGE_READ);

    //// データを追加
    //CvMat *src_sample = (CvMat*)cvRead(file, cvGetFileNodeByName(file, NULL, "SAMPLE"));
    //CvMat *dst_sample = cvCreateMat(src_sample->rows + 1, 3, CV_8UC1);
    //for (int j = 0; j < src_sample->rows * src_sample->cols; j++) dst_sample->data.ptr[j] = src_sample->data.ptr[j];
    //dst_sample->data.ptr[src_sample->rows * src_sample->cols + 0] = h;
    //dst_sample->data.ptr[src_sample->rows * src_sample->cols + 1] = s;
    //dst_sample->data.ptr[src_sample->rows * src_sample->cols + 2] = v;
    //CvMat *src_result = (CvMat*)cvRead(file, cvGetFileNodeByName(file, NULL, "RESULT"));
    //CvMat *dst_result = cvCreateMat(src_result->rows + 1, 1, CV_8UC1);
    //for (int j = 0; j < src_result->rows * src_result->cols; j++) dst_result->data.ptr[j] = src_result->data.ptr[j];
    //dst_result->data.ptr[src_result->rows * src_result->cols + 0] = (color > 0);

    //// 閉じる
    //cvReleaseFileStorage(&file);

    //// 保存
    //file = cvOpenFileStorage(filename, 0, CV_STORAGE_WRITE);
    //cvWrite(file, "SAMPLE", dst_sample);
    //cvWrite(file, "RESULT", dst_result);
    //cvReleaseMat(&dst_sample);
    //cvReleaseMat(&dst_result);
    //cvReleaseFileStorage(&file);

    //// 開く
    //file = cvOpenFileStorage(filename, 0, CV_STORAGE_READ);

    //// 学習用データ作成
    //CvMat *sample = (CvMat*)cvRead(file, cvGetFileNodeByName(file, NULL, "SAMPLE"));
    //CvMat *result = (CvMat*)cvRead(file, cvGetFileNodeByName(file, NULL, "RESULT"));
    //CvMat *tmp1 = cvCloneMat(sample);
    //CvMat *tmp2 = cvCloneMat(result);
    //CvMat *in = cvCreateMat(sample->rows, 3, CV_32FC1);
    //CvMat *out = cvCreateMat(result->rows, 1, CV_32FC1);
    //for (int j = 0; j < sample->rows * sample->cols; j++) in->data.fl[j] = (float)sample->data.ptr[j];
    //for (int j = 0; j < result->rows * result->cols; j++) out->data.fl[j] = (float)result->data.ptr[j];

    //// 閉じる
    //cvReleaseFileStorage(&file);

    //// 学習
    //CvTermCriteria criteria = cvTermCriteria(CV_TERMCRIT_EPS, 10000, FLT_EPSILON);
    //CvSVMParams param = CvSVMParams(CvSVM::C_SVC, CvSVM::RBF, 10.0, 0.1, 1.0, 10.0, 0.5, 0.1, NULL, criteria);
    //svm.train(in, out, NULL, NULL, param);

    //// 保存
    //svm.save(filename);
    //file = cvOpenFileStorage(filename, 0, CV_STORAGE_APPEND);
    //cvWrite(file, "SAMPLE", tmp1);
    //cvWrite(file, "RESULT", tmp2);
    //cvReleaseFileStorage(&file);

    //// さようなら
    //cvReleaseMat(&in);
    //cvReleaseMat(&out);
    //cvReleaseMat(&tmp1);
    //cvReleaseMat(&tmp2);
}

// --------------------------------------------------------------------------
// Virion::predictSVM(クラス)
// SVMの分類結果を閾値に変換
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::predictSVM(int color)
{
    //char filename[256];
 
    //// チェック
    //switch (abs(color)) {
    //    case 1:
    //        sprintf(filename, FILE_SVM_YELLOW);
    //        thresholds.maxYellowY = thresholds.maxYellowU = thresholds.maxYellowV = 0;
    //        thresholds.minYellowY = thresholds.minYellowU = thresholds.minYellowV = 255;
    //        break;
    //    case 2:
    //        sprintf(filename, FILE_SVM_GREEN);
    //        thresholds.maxGreenY = thresholds.maxGreenU = thresholds.maxGreenV = 0;
    //        thresholds.minGreenY = thresholds.minGreenU = thresholds.minGreenV = 255;
    //        break;
    //    case 3:
    //        sprintf(filename, FILE_SVM_WHITE);
    //        thresholds.maxWhiteY = thresholds.maxWhiteU = thresholds.maxWhiteV = 0;
    //        thresholds.minWhiteY = thresholds.minWhiteU = thresholds.minWhiteV = 255;
    //        break;
    //    case 4:
    //        sprintf(filename, FILE_SVM_BLACK);
    //        thresholds.maxBlackY = thresholds.maxBlackU = thresholds.maxBlackV = 0;
    //        thresholds.minBlackY = thresholds.minBlackU = thresholds.minBlackV = 255;
    //        break;
    //    default:
    //        break;
    //}

    //// 読み込み
    //svm.load(filename);

    //// 閾値を更新する
    //const int div = 4;
    //for (int h = 0; h < 256/div; h++) {
    //    for (int s = 0; s < 256/div; s++) {
    //        for (int v = 0; v < 256/div; v++) {
    //            // サンプル
    //            float tmp[] = {h*div, s*div, v*div};
    //            CvMat sample = cvMat(1, 3, CV_32FC1, tmp);

    //            // SVMによる分類
    //            if (svm.predict(&sample) > 0) {
    //                switch (abs(color)) {
    //                    case 1:
    //                        if (thresholds.minYellowY > h*div) thresholds.minYellowY = h*div;
    //                        if (thresholds.maxYellowY < h*div) thresholds.maxYellowY = h*div;
    //                        if (thresholds.minYellowU > s*div) thresholds.minYellowU = s*div;
    //                        if (thresholds.maxYellowU < s*div) thresholds.maxYellowU = s*div;
    //                        if (thresholds.minYellowV > v*div) thresholds.minYellowV = v*div;
    //                        if (thresholds.maxYellowV < v*div) thresholds.maxYellowV = v*div;
    //                        cvSetTrackbarPos("Y Max", "Yellow", thresholds.maxYellowY);
    //                        cvSetTrackbarPos("Y Min", "Yellow", thresholds.minYellowY);
    //                        cvSetTrackbarPos("U Max", "Yellow", thresholds.maxYellowU);
    //                        cvSetTrackbarPos("U Min", "Yellow", thresholds.minYellowU);
    //                        cvSetTrackbarPos("V Max", "Yellow", thresholds.maxYellowV);
    //                        cvSetTrackbarPos("V Min", "Yellow", thresholds.minYellowV);
    //                        break;
    //                    case 2:
    //                        if (thresholds.minGreenY > h*div) thresholds.minGreenY = h*div;
    //                        if (thresholds.maxGreenY < h*div) thresholds.maxGreenY = h*div;
    //                        if (thresholds.minGreenU > s*div) thresholds.minGreenU = s*div;
    //                        if (thresholds.maxGreenU < s*div) thresholds.maxGreenU = s*div;
    //                        if (thresholds.minGreenV > v*div) thresholds.minGreenV = v*div;
    //                        if (thresholds.maxGreenV < v*div) thresholds.maxGreenV = v*div;
    //                        cvSetTrackbarPos("Y Max", "Green", thresholds.maxGreenY);
    //                        cvSetTrackbarPos("Y Min", "Green", thresholds.minGreenY);
    //                        cvSetTrackbarPos("U Max", "Green", thresholds.maxGreenU);
    //                        cvSetTrackbarPos("U Min", "Green", thresholds.minGreenU);
    //                        cvSetTrackbarPos("V Max", "Green", thresholds.maxGreenV);
    //                        cvSetTrackbarPos("V Min", "Green", thresholds.minGreenV);
    //                        break;
    //                    case 3:
    //                        if (thresholds.minWhiteY > h*div) thresholds.minWhiteY = h*div;
    //                        if (thresholds.maxWhiteY < h*div) thresholds.maxWhiteY = h*div;
    //                        if (thresholds.minWhiteU > s*div) thresholds.minWhiteU = s*div;
    //                        if (thresholds.maxWhiteU < s*div) thresholds.maxWhiteU = s*div;
    //                        if (thresholds.minWhiteV > v*div) thresholds.minWhiteV = v*div;
    //                        if (thresholds.maxWhiteV < v*div) thresholds.maxWhiteV = v*div;
    //                        cvSetTrackbarPos("Y Max", "White", thresholds.maxWhiteY);
    //                        cvSetTrackbarPos("Y Min", "White", thresholds.minWhiteY);
    //                        cvSetTrackbarPos("U Max", "White", thresholds.maxWhiteU);
    //                        cvSetTrackbarPos("U Min", "White", thresholds.minWhiteU);
    //                        cvSetTrackbarPos("V Max", "White", thresholds.maxWhiteV);
    //                        cvSetTrackbarPos("V Min", "White", thresholds.minWhiteV);
    //                        break;
    //                    default:
    //                        if (thresholds.minBlackY > h*div) thresholds.minBlackY = h*div;
    //                        if (thresholds.maxBlackY < h*div) thresholds.maxBlackY = h*div;
    //                        if (thresholds.minBlackU > s*div) thresholds.minBlackU = s*div;
    //                        if (thresholds.maxBlackU < s*div) thresholds.maxBlackU = s*div;
    //                        if (thresholds.minBlackV > v*div) thresholds.minBlackV = v*div;
    //                        if (thresholds.maxBlackV < v*div) thresholds.maxBlackV = v*div;
    //                        cvSetTrackbarPos("Y Max", "Black", thresholds.maxBlackY);
    //                        cvSetTrackbarPos("Y Min", "Black", thresholds.minBlackY);
    //                        cvSetTrackbarPos("U Max", "Black", thresholds.maxBlackU);
    //                        cvSetTrackbarPos("U Min", "Black", thresholds.minBlackU);
    //                        cvSetTrackbarPos("V Max", "Black", thresholds.maxBlackV);
    //                        cvSetTrackbarPos("V Min", "Black", thresholds.minBlackV);
    //                        break;
    //                }
    //            }
    //        }
    //    }
    //}
}
