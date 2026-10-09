#include "./vision.h"

// --------------------------------------------------------------------------
// Vision::LoadDataMap(ファイル名)
// データマップを読み込む
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::loadDataMap(const char *filename)
{
    FILE *file;
    int width, height, layer, line, scale;
    int make = 0;

    // ファイルがあるか確認
    if (muFileExist(filename)) {
        // ファイルのフォーマットを確認
        file = fopen(filename, "rb");
        fread(&width, sizeof(int), 1, file);
        fread(&height, sizeof(int), 1, file);
        fread(&layer, sizeof(int), 1, file);
        fread(&line, sizeof(int), 1, file);
        fread(&scale, sizeof(int), 1, file);
        if (width != IMAGE_WIDTH || height != IMAGE_HEIGHT || layer != LAYER_NUM || line != LINE_NUM || scale != (int)METER_TO_PIXEL) make = 1;
        fclose(file);
    }
    else make = 1;

    // データマップを新規作成
    if (make) {
        if (!saveDataMap(filename)) return 0;
    }

    // データマップ読み込み
    if (!(file = fopen(filename, "rb"))) return 0;

    // 情報読み込み
    fread(&width, sizeof(int), 1, file);
    fread(&height, sizeof(int), 1, file);
    fread(&layer, sizeof(int), 1, file);
    fread(&line, sizeof(int), 1, file);
    fread(&scale, sizeof(int), 1, file);

    // スキャンライン合計
    int total = (line*((1<<layer)-1));

    // データマップに代入
    for (int i = 0; i < layer; i++) {
        int lineNum = line * (1<<i);
        for (int j = 0; j < lineNum; j++) {
            int k = line * ((1<<i)-1) + j;
            for (int h = 0; h < height; h++) {
                for (int w = 0; w < width; w++) {
                    float tmpData;
                    fread(&tmpData, sizeof(float), 1, file);
                    *((float*)dataMap[k]->imageData + h * width + w) = tmpData;
                }
            }
            printf("Loading data map...%2.0f％\r", 100 * ((double)k / total));
        }
    }

    printf("Loading data map...OK! \n");
    fclose(file);

    return 1;
}

// --------------------------------------------------------------------------
// Vision::saveDataMap(ファイル名)
// データマップを保存
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::saveDataMap(const char *filename)
{
    // ファイルを開く
    FILE *file = fopen(filename, "wb");

    // 失敗
    if (!file) {
        printf("Saving data map...failed!\n");
        return 0;
    }

    // サイズ
    int width = IMAGE_WIDTH, height = IMAGE_HEIGHT;
    fwrite(&width, sizeof(int), 1, file);
    fwrite(&height, sizeof(int), 1, file);

    // ラインの数
    int layer = LAYER_NUM, line = LINE_NUM;
    fwrite(&layer, sizeof(int), 1, file);
    fwrite(&line, sizeof(int), 1, file);

    // スケール
    int scale = METER_TO_PIXEL;
    fwrite(&scale, sizeof(int), 1, file);

    // マップ作成
    for (int i = 0; i < LAYER_NUM; i++) {
        // スキャンライン数
        int lineNum = LINE_NUM * (1<<i);

        // 角度の変化
        double theta_k = (2.0 * M_PI) / lineNum;

        // スキャンラインを走査
        for (int j = 0; j < lineNum; j++) {
            // i層j番目のスキャンライン
            int k = LINE_NUM * ((1<<i)-1) + j;

            // スキャンライン角度
            double theta = -(j * theta_k + M_PI/2.0);

            // スキャンライン
            CvPoint scanline;
            const int minLen = MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.30;
            const int maxLen = MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.95;

            // 始点
            int start = (int)(minLen + (i+0) * (maxLen - minLen) / LAYER_NUM);
            scanline.x = (int)(start * cos(theta) + images.center.x);
            scanline.y = (int)(start * sin(theta) + images.center.y);
            double startLen = CV_IMAGE_ELEM(images.distance, float, scanline.y, scanline.x) * METER_TO_PIXEL;

            // 終点
            int end = (int)(minLen + (i+1) * (maxLen - minLen) / LAYER_NUM);
            scanline.x = (int)(end * cos(theta) + images.center.x);
            scanline.y = (int)(end * sin(theta) + images.center.y);
            double endLen = CV_IMAGE_ELEM(images.distance, float, scanline.y, scanline.x) * METER_TO_PIXEL;

            // データ書く
            for (int h = 0; h < IMAGE_HEIGHT; h++) {
                for (int w = 0; w < IMAGE_WIDTH; w++) {
                    // 始めから終わりまで
                    for (int l = (int)startLen; ; l++) {
                        CvPoint pt;
                        pt.x = (int)(l * cos(theta) + w);
                        pt.y = (int)(l * sin(theta) + h);

                        // 画面外
                        if (pt.x < 0 || pt.x >= IMAGE_WIDTH || pt.y < 0 || pt.y >= IMAGE_HEIGHT) {
                            float mapData = -1.0;
                            fwrite(&mapData, sizeof(float), 1, file);
                            break;
                        }

                        //// スキャンライン外
                        //if (l > endLen) {
                        //    float mapData = -1.0;
                        //    fwrite(&mapData, sizeof(float), 1, file);
                        //    break;
                        //}

                        // 白線
                        if (CV_IMAGE_ELEM(images.map, uchar, pt.y, pt.x)) {
                            float mapData = (float)(l * PIXEL_TO_METER);
                            fwrite(&mapData, sizeof(float), 1, file);
                            break;
                        }
                    }
                }
            }
            printf("Saving data map...%2.0f％\r", 100 * ((double)k / TOTAL_LINE_NUM));
        }
    }

    // ファイル閉じる
    fclose(file);
    printf("Saving data map...OK!  \n");

    return 1;
}