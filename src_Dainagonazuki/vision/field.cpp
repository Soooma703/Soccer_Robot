#include "./vision.h"

// --------------------------------------------------------------------------
// Vision::detectField(データ)
// フィールドを検出
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::detectField(Data &data)
{
	double max = 0;
	CvSeq *contour = NULL, *maxContour = NULL;
	CvMemStorage *contourStorage = cvCreateMemStorage();
	//ストレージに処理中のゴミが溜まるため子ストレージを作ってます！（消すとたまにプログラムが落ちるバグが出る）
	CvMemStorage *child_contourStorage = cvCreateChildMemStorage(contourStorage);

	// Fキーで表示/非表示
	static int show = 0;
	if (muKeyPush('F')) show ^= 1;

	// 膨張・縮小
	cvMorphologyEx(images.green, images.field, NULL, NULL, CV_MOP_OPEN, 2);
	cvMorphologyEx(images.green, images.field, NULL, NULL, CV_MOP_CLOSE, 2);
	cvDilate(images.field, images.field, NULL, 2);
	//cvMorphologyEx(images.green, images.field, NULL, NULL, CV_MOP_CLOSE, 1);

	//縮小(フィールド外のボールを見るため)
	cvErode(images.field, images.field, NULL, 2);

	// 中心円を描く
	const int radius = MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.3;
	cvCircle(images.field, images.center, radius, cvScalarAll(255), -1);

	// 輪郭を抽出
	cvFindContours(images.field, child_contourStorage, &contour, sizeof(CvContour), CV_RETR_EXTERNAL, CV_CHAIN_APPROX_SIMPLE);

	// 一番大きい領域を求める
	while (contour) {
		double size = fabs(cvContourArea(contour, CV_WHOLE_SEQ));
		if (size > max) {
			maxContour = contour;
			max = size;
		}
		else{};
		contour = contour->h_next;
	}

	// 初期化
	cvZero(images.field);

	// 見つかった
	if (maxContour) {
		// 凸包を求める
		CvSeq *hull = cvConvexHull2(maxContour);

		// 凸包を構成する点
		CvPoint *pts = new CvPoint[hull->total];
		for (int i = 0; i < hull->total; ++i) pts[i] = **(CvPoint**)cvGetSeqElem(hull, i);

		// フィールド領域を描画
		cvFillConvexPoly(images.field, pts, hull->total, cvScalarAll(255));
		cvAnd(images.field, images.mask, images.field);

		// 表示
		if (data.debug && show) {
			for (int i = 0; i < hull->total; i++) {
				int j = (i == hull->total - 1) ? 0 : i + 1;
				cvLine(images.camera, pts[i], pts[j], CV_RGB(0, 255, 0));
			}
		}

		// 重心を求める
		CvMoments moments;
		cvMoments(images.field, &moments, 1);
		int my = (int)(moments.m01 / moments.m00);
		int mx = (int)(moments.m10 / moments.m00);

		// 距離・角度を計算
		data.greenMoment.angle = CV_IMAGE_ELEM(images.angle, float, my, mx);
		data.greenMoment.distance = CV_IMAGE_ELEM(images.distance, float, my, mx);

		// メモリ解放
		delete[] pts;
	}
	// 見つからない
	else data.greenMoment.distance = -1.0;

	// フィールド中心の位置・距離・角度
	data.center.position.x = 0.0;
	data.center.position.y = 0.0;
	data.center.distance = muDistance(data.position, data.center.position);
	data.center.angle = muAngle(data.position, data.center.position, data.position.angle);

	// 敵ゴールの位置・距離・角度
	data.goal.position.x = FIELD_HEIGHT / 2;
	data.goal.position.y = 0.0;
	data.goal.distance = muDistance(data.position, data.goal.position);
	data.goal.angle = muAngle(data.position, data.goal.position, data.position.angle);

	// 味方ゴールの位置・距離・角度
	data.myGoal.position.x = -FIELD_HEIGHT / 2;
	data.myGoal.position.y = 0.0;
	data.myGoal.distance = muDistance(data.position, data.myGoal.position);
	data.myGoal.angle = muAngle(data.position, data.myGoal.position, data.position.angle);

	// メモリ解放(子ストレージから解放してね)
	cvReleaseMemStorage(&child_contourStorage);
	cvReleaseMemStorage(&contourStorage);
	//cvRelease((void**)&contour);
	//cvClearSeq(contour);
}