#include "./vision.h"

// --------------------------------------------------------------------------
// Vision::detectLines(データ)
// 白線を検出
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::detectLines(Data &data)
{
	const int minLen = (int)(MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.30);
	const int maxLen = (int)(MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.95);

	// 白線と重なっている線を数える
	int online = 0;

	// Lキーで表示/非表示
	static int show = 0;
	if (muKeyPush('L')) show ^= 1;

	// フィールドとの論理積
	cvAnd(images.white, images.field, images.lines);

	// 膨張
	cvDilate(images.lines, images.lines,NULL,1);
	//cvDilate(images.lines, images.lines);
	//cvDilate(images.lines, images.lines);
	cvErode(images.lines, images.lines,NULL,1);

	// エッジとの論理積
	//cvAnd(images.lines, images.edges, images.lines);

	// ここから白線検出
	for (int i = 0; i < LAYER_NUM; i++) {
		// スキャンライン数
		int lineNum = LINE_NUM;

		// 角度の変化
		double theta_k = (2.0 * M_PI) / lineNum;

		// 始点･終点
		int start = (int)(minLen + (i + 0) * (maxLen - minLen) / LAYER_NUM);
		int end = (int)(minLen + (i + 1) * (maxLen - minLen) / LAYER_NUM);

		// スキャンラインを走査
		for (int j = 0; j < lineNum; j++) {
			// i層j番目のスキャンライン
			int k = LINE_NUM * i + j;

			// スキャンライン角度
			double theta = -(j * theta_k + M_PI / 2.0);

			// 初期化
			lines[k].distance = -1.0;
			lines[k].angle = 0.0;
			onlines[k].distance = -1.0;

			double startonline = 0.0;
			double endonline = 0.0;

			// 始めから終わりまで
			for (int l = start; l < end; l++) {
				// スキャン点
				CvPoint scanline;
				scanline.x = (int)(l * cos(theta) + images.center.x);
				scanline.y = (int)(l * sin(theta) + images.center.y);
				uchar white = CV_IMAGE_ELEM(images.lines, uchar, scanline.y, scanline.x);
				//uchar white = CV_IMAGE_ELEM(images.white, uchar, scanline.y, scanline.x);

				// 緑領域チェック用
				CvPoint greenPoint;
				greenPoint.x = (int)((l - 1) * cos(theta) + images.center.x);
				greenPoint.y = (int)((l - 1) * sin(theta) + images.center.y);
				uchar green = CV_IMAGE_ELEM(images.green, uchar, greenPoint.y, greenPoint.x);

				// スキャンライン表示
				if (data.debug && show) cvCircle(images.camera, scanline, 0, CV_RGB(128, 128, 128));

				// 緑→白の部分が見つかった
				if (white > 0 && lines[k].distance < 0.0) {
					CvPoint DePoint;

					DePoint.x = scanline.x - 20;
					DePoint.y = scanline.y;

					// 検出した白線を表示
					lines[k].angle = CV_IMAGE_ELEM(images.angle, float, scanline.y, scanline.x);
					lines[k].distance = CV_IMAGE_ELEM(images.distance, float, scanline.y, scanline.x);// +muRandRange(-100, 100)*0.001;

					//if (k < LINE_NUM)
					startonline = lines[k].distance;

					// 白線との距離を表示
					//if (k != 2){
					//	cvDrawText(images.camera, DePoint, "%4.3fm", lines[k].distance);
					//}
					//else{
					//	cvDrawText(images.camera, DePoint, "   %4.3fm", lines[k].distance);
					//}

					// 表示
					if (data.debug && show) cvCircle(images.camera, scanline, 2, CV_RGB(0, 0, 255));
					//else break;
				}

				// 白線の上に乗ってるか否か判定
				if (endonline == 0.0 && white <= 0 && startonline > 0.0 && startonline < 3.0) {
					endonline = CV_IMAGE_ELEM(images.distance, float, scanline.y, scanline.x);
				}
				else if (endonline == 0.0 && white > 0 && startonline > 0.0 && startonline < 3.0 && l == end - 1){
					//endonline = CV_IMAGE_ELEM(images.distance, float, scanline.y, scanline.x);
				}
			}
			data.lines[k].angle = lines[k].angle;
			data.lines[k].distance = lines[k].distance;
			if (endonline < 3.0 && endonline > 0.0 && (endonline - startonline) > 0.5){
				online++;
				onlines[k].distance = endonline;
			}
		}
	}
	//printf("ON LINE NUM = %d \n", online);
}