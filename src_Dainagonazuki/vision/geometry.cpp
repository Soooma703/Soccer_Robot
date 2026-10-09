#include "./vision.h"

// --------------------------------------------------------------------------
// Vision::loadGeometry(ファイル名)
// ジオメトリファイルの読み込み
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::loadGeometry(const char *filename)
{
	FILE *file;
	int width, height;
	int make = 0;

	// ファイルがあるか確認
	if (muFileExist(filename)) {
		// ファイルのフォーマットを確認
		file = fopen(filename, "rb");
		fread(&width, sizeof(int), 1, file);
		fread(&height, sizeof(int), 1, file);
		if (width != IMAGE_WIDTH || height != IMAGE_HEIGHT) make = 1;
		fclose(file);
	}
	else make = 1;

	// ジオメトリデータを新規作成
	if (make) {
		const int num = 16;
#if (CAMERA_SIZE)
		double pixel[num] = { 0, 62, 76, 90, 100, 108, 118, 122, 152, 168, 182, 190, 196, 202, 206, 208 };
#else
		double pixel[num] = { 0, 31, 38, 45, 50, 54, 59, 61, 76, 84, 91, 95, 98, 101, 103, 104 };
#endif	
		double distance[num] = { 0.0, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0 };
		if (!saveGeometry(filename, pixel, distance, num)) return 0;
	}

	printf("Loading geometry...");

	// ファイルを開く
	if (!(file = fopen(filename, "rb"))) return 0;

	// サイズ読み込み
	fread(&width, sizeof(int), 1, file);
	fread(&height, sizeof(int), 1, file);

	// ジオメトリの読み込み
	for (int i = 0; i < height; i++) {
		for (int j = 0; j < width; j++) {
			fread((float*)images.distance->imageData + i * images.distance->width + j, sizeof(float), 1, file);
			fread((float*)images.angle->imageData + i * images.angle->width + j, sizeof(float), 1, file);
		}
	}

	// ファイルを閉じる
	fclose(file);

	// 完了
	printf("OK!\n");

	return 1;
}

// --------------------------------------------------------------------------
// Vision::loadBallGeometry(ファイル名)
// ジオメトリファイルの読み込み
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::loadBallGeometry(const char *filename)
{
	FILE *file;
	int width, height;
	int make = 0;

	// ファイルがあるか確認
	if (muFileExist(filename)) {
		// ファイルのフォーマットを確認
		file = fopen(filename, "rb");
		fread(&width, sizeof(int), 1, file);
		fread(&height, sizeof(int), 1, file);
		if (width != IMAGE_WIDTH || height != IMAGE_HEIGHT) make = 1;
		fclose(file);
	}
	else make = 1;

	// ジオメトリデータを新規作成
	if (make) {
		const int num = 16;
		double pixel[num] = { 0, 30, 37, 43, 48, 53, 57, 61, 76, 85, 91, 96, 99, 103, 105, 106 };
		double distance[num] = { 0.0, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0 };
		if (!saveGeometry(filename, pixel, distance, num)) return 0;
	}

	printf("Loading Ballgeometry...");

	// ファイルを開く
	if (!(file = fopen(filename, "rb"))) return 0;

	// サイズ読み込み
	fread(&width, sizeof(int), 1, file);
	fread(&height, sizeof(int), 1, file);


	// ジオメトリの読み込み
	for (int i = 0; i < height; i++) {
		for (int j = 0; j < width; j++) {
			fread((float*)images.balldistance->imageData + i * images.balldistance->width + j, sizeof(float), 1, file);
			fread((float*)images.ballangle->imageData + i * images.ballangle->width + j, sizeof(float), 1, file);
		}
	}

	// ファイルを閉じる
	fclose(file);

	// 完了
	printf("OK!\n");

	return 1;
}

// --------------------------------------------------------------------------
// Vision::saveGeometry(ファイル名, ピクセル距離, 実際の距離, サンプル数)
// ジオメトリファイルの保存
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::saveGeometry(const char *filename, double *pixels, double *distances, int num)
{
	float max = 0.0;
	CvSize size = cvSize((int)IMAGE_WIDTH, (int)IMAGE_HEIGHT);
	CvPoint center = cvPoint((int)IMAGE_HALF_WIDTH, (int)IMAGE_HALF_HEIGHT);
	IplImage *tmpDistance = cvCreateImage(size, IPL_DEPTH_8U, 1);
	IplImage *tmpAngle = cvCreateImage(size, IPL_DEPTH_8U, 1);

	// メモリ確保
	float *distance = new float[tmpDistance->imageSize];
	float *angle = new float[tmpAngle->imageSize];

	// 多項式近似
	double *x = muPolyfit(pixels, distances, num);

	// 取得したピクセル数と距離より距離マップを作成
	for (int i = 0; i < size.height; i++) {
		for (int j = 0; j < size.width; j++) {
			// 距離
			float r = muDistance((double)center.x, (double)center.y, (double)i, (double)j);
			distance[i*size.width + j] = (float)(x[5] * pow5(r) + x[4] * pow4(r) + x[3] * pow3(r) + x[2] * pow2(r) + x[1] * r + x[0]);

			// 最大距離
			if (distance[i*size.width + j] > max) max = distance[i*size.width + j];

			// 角度
			angle[i*size.width + j] = (float)(-muLimit2PI((double)atan2((float)(i - center.y), (float)(j - center.x)) + M_PI / 2.0));
		}
	}

	// 結果を0～255に正規化
	for (int i = 0; i < size.height; i++) {
		for (int j = 0; j < size.width; j++) {
			tmpDistance->imageData[i*size.width + j] = (unsigned char)(distance[i*size.width + j] * 255 / max);
			tmpAngle->imageData[i*size.width + j] = (unsigned char)fabs(angle[i*size.width + j] * 255 / M_PI);
		}
	}

	// 表示
	cvNamedWindow("Distance");
	cvMoveWindow("Distance", 253, 0);
	cvShowImage("Distance", tmpDistance);
	cvNamedWindow("Angle");
	cvMoveWindow("Angle", 253, 324);
	cvShowImage("Angle", tmpAngle);

	// ファイルに保存
	if (muQuestion("ジオメトリデータを保存しますか？")) {
		// ファイルを開く
		FILE *file = fopen(filename, "wb");

		// ファイルが開けなかった
		if (!file) {
			muError("ジオメトリデータの書き込みに失敗しました");
			fclose(file);
			return 0;
		}

		// 画像サイズ
		fwrite(&size.width, sizeof(int), 1, file);
		fwrite(&size.height, sizeof(int), 1, file);

		// データ書き込み
		for (int i = 0; i < size.height; i++) {
			for (int j = 0; j < size.width; j++) {
				fwrite((float*)(distance + i*size.width + j), sizeof(float), 1, file);
				fwrite((float*)(angle + i*size.width + j), sizeof(float), 1, file);
			}
		}

		// ファイルを閉じる
		fclose(file);
	}

	// 終了
	cvDestroyWindow("Distance");
	cvDestroyWindow("Angle");
	cvReleaseImage(&tmpDistance);
	cvReleaseImage(&tmpAngle);
	delete[] distance;
	delete[] angle;

	return 1;
}

// --------------------------------------------------------------------------
// Vision::calibGeometry(ファイル名)
// 距離校正の実行
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::calibGeometry(const char *filename)
{
	const int num = 20;
	static int pos = 1;
	static int distance = 0;
	static double pixels[num];  // 中心からのピクセル距離
	double checkDistance[num] = { 0.0, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 6.5, 7.0 };

	// 正面の白線を見つける
	const int minLength = 30;//60; //30;
	const int maxLength = 115;//230; //115;
	for (int i = minLength; i < maxLength; i++) {
		double theta = -M_PI / 2.0;
		CvPoint scanline;
		scanline.x = (int)(i * cos(theta) + images.center.x);
		scanline.y = (int)(i * sin(theta) + images.center.y);
		uchar val = CV_IMAGE_ELEM(images.white, uchar, scanline.y, scanline.x);
		cvCircle(images.camera, scanline, 0, CV_RGB(255, 0, 0));
		// 白線が見つかった
		if (val > 0) {
			cvCircle(images.camera, scanline, 3, CV_RGB(255, 0, 0));
			distance = i;
			break;
		}
	}

	// Enterで進む
	if (muKeyPush(VK_F11)) {
		pixels[pos] = (double)distance;
		pos++;
	}

	// Backspaceで戻る
	if (muKeyPush(VK_BACK)) {
		pos--;
		pixels[pos] = 0.0;
	}

	// データがとれたよ
	if (pos >= num) {
		pixels[0] = 0;
		saveGeometry(filename, pixels, checkDistance, num);
		loadGeometry(filename);
		pos = 1;
	}
	if (pos < 1) pos = 1;

	// 情報
	printf("赤い点から%2.2fmのところにロボットを置いてください(%d/%d) \n", checkDistance[pos], pos, num);
	for (int i = 1; i < num; i++) printf("%.0f ", pixels[i]);
	printf("\nF11:次へ Backspace:やりなおし Esc:キャンセル\n");
}

// --------------------------------------------------------------------------
// Vision::calibBallGeometry(ファイル名)
// ボール距離校正の実行
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::calibBallGeometry(const char *filename)
{
	const int num = 16;
	static int pos = 1;
	static int distance = 0;
	static double pixels[num];  // 中心からのピクセル距離
	double checkDistance[num] = { 0.0, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0 };

	// 正面の白線を見つける
	const int minLength = 30;
	const int maxLength = 115;
	for (int i = minLength; i < maxLength; i++) {
		double theta = -M_PI / 2.0;
		CvPoint scanline;
		scanline.x = (int)(i * cos(theta) + images.center.x);
		scanline.y = (int)(i * sin(theta) + images.center.y);
		uchar val = CV_IMAGE_ELEM(images.ball, uchar, scanline.y, scanline.x);
		cvCircle(images.camera, scanline, 0, CV_RGB(255, 0, 0));
		// 白線が見つかった
		if (val > 0) {
			cvCircle(images.camera, scanline, 3, CV_RGB(255, 0, 0));
			distance = i;
			break;
		}
	}

	// Enterで進む
	if (muKeyPush(VK_F11)) {
		pixels[pos] = (double)distance;
		pos++;
	}

	// Backspaceで戻る
	if (muKeyPush(VK_BACK)) {
		pos--;
		pixels[pos] = 0.0;
	}

	// データがとれたよ
	if (pos >= num) {
		pixels[0] = 0;
		saveGeometry(filename, pixels, checkDistance, num);
		loadGeometry(filename);
		pos = 1;
	}
	if (pos < 1) pos = 1;

	// 情報
	printf("赤い点から%2.2fmのところにロボットを置いてください(%d/%d) \n", checkDistance[pos], pos, num);
	for (int i = 1; i < num; i++) printf("%.0f ", pixels[i]);
	printf("\nF11:次へ Backspace:やりなおし Esc:キャンセル\n");
}