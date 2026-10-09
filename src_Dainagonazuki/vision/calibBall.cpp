#include "./vision.h"

void Vision::calibBall(Data &data){
	const int Srch_W = 3;
	const int Wnd = Srch_W * 2;
	const int Max_count = (((1 + Srch_W * 2 + 1) * (Srch_W * 2 + 1) / 2)
		* ((1 + Srch_W * 2 + 1) * (Srch_W * 2 + 1) / 2)
		* ((1 + Srch_W * 2 + 1) * (Srch_W * 2 + 1) / 2));
	printf("ボール認識：ボールを右クリックしてスポイト\n");
	printf("Max_count : %d\n", Max_count);

	double nearest = DBL_MAX;
	CvSeq  *contour = NULL, *maxContour = NULL;
	CvMemStorage *contourStorage = cvCreateMemStorage();
	//ストレージに処理中のゴミが溜まるため子ストレージを作ってます！（消すとたまにプログラムが落ちるバグが出る）
	CvMemStorage *child_contourStorage = cvCreateChildMemStorage(contourStorage);

	// Bキーで表示/非表示
	static int show = 1;
	if (muKeyPush('B')) show ^= 1;

	// フィールドとの論理積
	if (data.ball_color == RED)    cvAnd(images.red, images.field, images.ball);
	if (data.ball_color == YELLOW) cvAnd(images.yellow, images.field, images.ball);

	// 膨張・縮小
	//cvMorphologyEx(images.ball, images.ball, NULL, NULL, CV_MOP_CLOSE);

	// 輪郭を抽出
	// CV_RETR_EXTERNAL:最も外側の輪郭のみ抽出
	// CV_CHAIN_APPROX_SIMPLE：
	//cvFindContours(images.ball, contourStorage, &contour, sizeof(CvContour), CV_RETR_EXTERNAL, CV_CHAIN_APPROX_SIMPLE);
	//contour = cvCreateSeq(CV_SEQ_POLYGON, sizeof(CvSeq), sizeof(CvPoint), contourStorage);
	cvFindContours(images.ball, child_contourStorage, &contour, sizeof(CvContour), CV_RETR_EXTERNAL, CV_CHAIN_APPROX_NONE);

	static BOOL ball_asign = FALSE;	// ボール指定フラグ

	// 輪郭座標取得を取得し、クリック座標と比較
	CvPoint* contour_point;		// 輪郭座標
	CvMoments contour_moments;	// 輪郭重心
	int contour_itelater = 0;		// 輪郭シーケンスのインデックス
	while (contour) {
		cvZero(images.ball);
		cvDrawContours(images.ball, contour, CV_RGB(255, 255, 255), CV_RGB(255, 255, 255), -1, CV_FILLED);
		//for (contour_itelater = 0; contour_itelater < contour->total; contour_itelater++){
		cvShowImage("ball", images.ball);	// forDebug

		//contour_point = CV_GET_SEQ_ELEM(CvPoint, contour, contour_itelater);

		// 重心を求める
		cvMoments(contour, &contour_moments, 1);
		//cvMoments(images.ball, &contour_moments, 1);
		int my = (int)(contour_moments.m01 / contour_moments.m00);
		int mx = (int)(contour_moments.m10 / contour_moments.m00);

		// クリック座標と重心のピクセル距離が一定値以内
		int x_dis = data.click_pos.x - mx, y_dis = data.click_pos.y - my;
		float distance = sqrt(x_dis * x_dis + y_dis * y_dis);
		//printf("[%d]distance : %f\n", contour_itelater,distance);	// fordebug

		if ((20 > distance) && (distance != 0)){
			ball_asign = TRUE;
			break;
		}
		contour = contour->h_next;
		contour_itelater++;
	}

	/*for (int i = 0; i < contour_itelater; i++){
	contour = contour->h_next;
	}*/


	if (ball_asign){
		// クリック座標と近い輪郭のみを新しくCvSeqに格納し、描画
		//CV_GET_SEQ_ELEM(CvPoint, contour, contour_itelater);

		IplImage *MaskforInline, *MaskforOutline;		// ボール領域内外を分けるマスク
		MaskforInline = cvCreateImage(cvSize(images.ball->width, images.ball->height), images.ball->depth, images.ball->nChannels);
		MaskforOutline = cvCreateImage(cvSize(images.ball->width, images.ball->height), images.ball->depth, images.ball->nChannels);
		cvZero(MaskforInline);
		cvZero(MaskforOutline);
		cvNot(MaskforOutline, MaskforOutline);

		cvDrawContours(MaskforInline, contour, CV_RGB(255, 255, 255), CV_RGB(255, 255, 255), -1, CV_FILLED);
		cvDrawContours(MaskforOutline, contour, CV_RGB(0, 0, 0), CV_RGB(0, 0, 0), -1, CV_FILLED);

		//cvShowImage("Mask_Inside_of_line", MaskforInline);
		cvShowImage("Mask_Outside_of_line", MaskforOutline);

		// マスク後の画像たち
		IplImage* Masked_Inside, *Masked_Outside;
		Masked_Inside = cvCreateImage(cvSize(images.ball->width, images.ball->height), images.ball->depth, 1);
		Masked_Outside = cvCreateImage(cvSize(images.ball->width, images.ball->height), images.ball->depth, 1);

		// 最適な閾値求めます
		int maxY, minY, maxU, minU, maxV, minV, count = 0;
		float percent;
		int pixnum_of_outside, pixnum_of_inside;
		for (int i = 0; i <= Srch_W * 2; i++){
			for (int i_base = 0; i_base < i; i_base++){
				for (int j = 0; j <= Srch_W * 2; j++){
					for (int j_base = 0; j_base < j; j_base++){
						for (int k = 0; k <= Srch_W * 2; k++){
							for (int k_base = 0; k_base < k; k_base++){
								// 2値化
								cvThreshold(images.Y, images.red, thresholds->maxRedY + Srch_W + i_base - i, 0, CV_THRESH_TOZERO_INV);
								cvThreshold(images.red, images.red, thresholds->minRedY - Srch_W + i_base, 255, CV_THRESH_BINARY);
								cvThreshold(images.U, images.buf, thresholds->maxRedU + Srch_W + j_base - j, 0, CV_THRESH_TOZERO_INV);
								cvThreshold(images.buf, images.buf, thresholds->minRedU - Srch_W + j_base, 255, CV_THRESH_BINARY);
								cvAnd(images.red, images.buf, images.red);
								cvThreshold(images.V, images.buf, thresholds->maxRedV + Srch_W + k_base - k, 0, CV_THRESH_TOZERO_INV);
								cvThreshold(images.buf, images.buf, thresholds->minRedV - Srch_W + k_base, 255, CV_THRESH_BINARY);
								cvAnd(images.red, images.buf, images.red);
								// マスクで切り抜き
								cvAnd(images.red, images.mask, images.red);

								// フィールドとの論理積
								if (data.ball_color == RED)    cvAnd(images.red, images.field, images.ball);
								if (data.ball_color == YELLOW) cvAnd(images.yellow, images.field, images.ball);

								// 膨張・縮小
								cvMorphologyEx(images.ball, images.ball, NULL, NULL, CV_MOP_CLOSE);

								// マスク
								cvAnd(images.ball, MaskforInline, Masked_Inside);		// 外黒中白
								cvAnd(images.ball, MaskforOutline, Masked_Outside);		// 外白中黒

								// ボール領域内外のヒストグラムを作成
								float range_0[] = { 0, 256 };
								float *ranges[] = { range_0 };
								int hist_size = 256;
								CvHistogram *Inside_hist, *Outside_hist;
								Inside_hist = cvCreateHist(1, &hist_size, CV_HIST_ARRAY, ranges, 1);
								Outside_hist = cvCreateHist(1, &hist_size, CV_HIST_ARRAY, ranges, 1);

								cvCalcHist(&Masked_Inside, Inside_hist, 0, NULL);
								cvCalcHist(&Masked_Outside, Outside_hist, 0, NULL);


								pixnum_of_outside = cvRound(cvGetReal1D(Outside_hist->bins, 255));
								pixnum_of_inside = cvRound(cvGetReal1D(Inside_hist->bins, 255));

								// 評価
								int maxvalue = 0, nowvalue = 0;
								float Ki = 20;
								/*pixnumつかって評価します*/
								nowvalue = pixnum_of_inside * Ki + pixnum_of_inside;

								// 比較
								if (maxvalue < nowvalue) {
									maxY = thresholds->maxRedY + Srch_W + i_base - i;
									minY = thresholds->minRedY - Srch_W + i_base;
									maxU = thresholds->maxRedU + Srch_W + j_base - j;
									minU = thresholds->minRedU - Srch_W + j_base;
									maxV = thresholds->maxRedV + Srch_W + k_base - k;
									minV = thresholds->minRedV - Srch_W + k_base;
									maxvalue = nowvalue;
								}

								count++;
								percent = count / Max_count;
							}
						}
					}
				}
			}
			printf("count : %d\npercent : %f \n", count, percent);
		}
		/*for (int i = 0; i < contour_itelater; i++){
		contour = contour->h_prev;
		}*/

		/* 楕円検出 */
		//for (int i = 0; i < contour->total; ++i){
		//	size_t count = contour[i].total;
		//	if (count < 150 || count > 1000) continue; // (小さすぎる||大きすぎる)輪郭を除外

		//	cv::Mat pointsf;
		//	
		//}

		printf("OUTSIDE:%d, INSIDE:%d\n", pixnum_of_outside, pixnum_of_inside);

		IplImage *threshold_red, *threshold_ball;
		threshold_red = cvCreateImage(cvSize(images.ball->width, images.ball->height), images.ball->depth, 1);
		threshold_ball = cvCreateImage(cvSize(images.ball->width, images.ball->height), images.ball->depth, 1);

		// 求めたSIKII値で2値化した画像を表示してみます。
		cvThreshold(images.Y, threshold_red, maxY, 0, CV_THRESH_TOZERO_INV);
		cvThreshold(threshold_red, threshold_red, minY, 255, CV_THRESH_BINARY);
		cvThreshold(images.U, images.buf, maxU, 0, CV_THRESH_TOZERO_INV);
		cvThreshold(images.buf, images.buf, minU, 255, CV_THRESH_BINARY);
		cvAnd(threshold_red, images.buf, threshold_red);
		cvThreshold(images.V, images.buf, maxV, 0, CV_THRESH_TOZERO_INV);
		cvThreshold(images.buf, images.buf, minV, 255, CV_THRESH_BINARY);
		cvAnd(threshold_red, images.buf, threshold_red);
		// マスクで切り抜き
		cvAnd(threshold_red, images.mask, threshold_red);

		// フィールドとの論理積
		if (data.ball_color == RED)    cvAnd(threshold_red, images.field, threshold_ball);

		// 膨張・縮小
		cvMorphologyEx(threshold_ball, threshold_ball, NULL, NULL, CV_MOP_CLOSE);

		cvShowImage("threshold_ballくん", threshold_ball);
		cvShowImage("threshold_redくん", threshold_red);
		// マスク
		//cvAnd(images.ball, MaskforInline, Masked_Inside);		// 外黒中白
		//cvAnd(images.ball, MaskforOutline, Masked_Outside);		// 外白中黒

		cvWaitKey(600000);

		// -----------------円検出-----------------

		//CvSeq *circles = 0;		// 円情報シーケンス
		//CvMemStorage *circle_storage = cvCreateMemStorage(0);		// 動的拡張可能な円情報メモリストレージ

		//// 引数（image, circles, method, dp, minDist, param1, param2, minRadius, maxRadius）
		//circles = cvHoughCircles(images.red, circle_storage, CV_HOUGH_GRADIENT, 1, 10, 10, 50, 1, images.camera->height / 4);
		//
		//float *p;
		//for (int i = 0; i < circles->total; i++){
		//	p = (float *)cvGetSeqElem(circles, i);
		//	cvCircle(images.camera, cvPoint(cvRound(p[0]), cvRound(p[1])), 3, CV_RGB(0, 255, 0), -1, 8, 0);
		//	cvCircle(images.camera, cvPoint(cvRound(p[0]), cvRound(p[1])), cvRound(p[2]), CV_RGB(255, 0, 0), 3, 8, 0);
		//}
		// -----------------円検出-----------------


		// 一番近くにあるものを見つける
		while (contour) {
			CvRect boundingRect = cvBoundingRect(contour);
			double dist = CV_IMAGE_ELEM(images.distance, float, boundingRect.y, boundingRect.x);

			// 距離を比較
			if (dist < nearest) {
				maxContour = contour;
				nearest = dist;
			}
			contour = contour->h_next;
		}

		// 初期化
		cvZero(images.ball);

		// ボールが見つかった
		if (maxContour) {//maxContour
			// ボール領域を描画
			cvDrawContours(images.ball, maxContour, cvScalarAll(255), cvScalarAll(255), 0, CV_FILLED);

			// 点列を含む矩形を求める
			CvRect ballRect = cvBoundingRect(maxContour);

			// ボールの距離・角度
			Polar ball;

			// 距離/角度
			double min, max;
			cvMinMaxLoc(images.distance, &min, NULL, NULL, NULL, images.ball);
			ball.distance = min;
			cvMinMaxLoc(images.angle, &min, &max, NULL, NULL, images.ball);
			ball.angle = muAngleBetween(min, max);

			// 重心を求める
			CvMoments moments;
			cvMoments(images.ball, &moments, 1);
			int my = (int)(moments.m01 / moments.m00);
			int mx = (int)(moments.m10 / moments.m00);
			//ball.distance = CV_IMAGE_ELEM(images.distance, float, my, mx);
			ball.angle = CV_IMAGE_ELEM(images.angle, float, my, mx);

			// ボール高さ検出用パラメータ
			double height = 0.0;
			const double ball_diameter = 0.23;  // ボール直径
			const double robot_height = 0.75;   // ロボットの高さ

			// ボール距離(理論値)
			double tmpDistance = ball_diameter / muAngleDifference(min, max);

			// 実測値と理論値を比べて小さい値の方を採用する
			if (ball.distance > tmpDistance) {
				height = robot_height * (1.0 - tmpDistance / ball.distance);
				ball.distance = tmpDistance;
			}

			// 位置
			Position pos;
			pos.x = data.position.x + ball.distance * cos(ball.angle + data.position.angle);
			pos.y = data.position.y + ball.distance * sin(ball.angle + data.position.angle);
			pos.z = height;

			// 前フレームで見えていなかったらフィルタをリセット
			if (data.ball.raw.distance < 0.0) kalmanBall.setState(pos.x, pos.y, pos.z);

			// カルマンフィルタによる予測
			const float *prediction = kalmanBall.predict(pos.x, pos.y, pos.z);

			// 生データを保存
			data.ball.raw.distance = ball.distance;
			data.ball.raw.angle = ball.angle;

			// 位置・速度
			pos.x = prediction[0];
			pos.y = prediction[1];
			pos.z = prediction[2];
			data.ball.speed.x = prediction[3] / (data.loopTime * 0.001);
			data.ball.speed.y = prediction[4] / (data.loopTime * 0.001);
			data.ball.speed.z = prediction[5] / (data.loopTime * 0.001);
			data.ball.speed.norm = muNorm(data.ball.speed);
			data.ball.speed.theta = muTheta(data.ball.speed);

			// ボール情報
			data.ball.position.x = pos.x;
			data.ball.position.y = pos.y;
			data.ball.position.z = pos.z;
			data.ball.distance = muDistance(data.position, data.ball.position);
			data.ball.angle = muAngle(data.position, data.ball.position, data.position.angle);
			data.ball.time = muGetTickCount();

			//data.ball.mx = mx;//移動座標系でのボール位置
			//data.ball.my = my;

			// ボール表示
			if (data.debug && show) {
				// ボールを四角形で囲むよ
				CvPoint minPoint, maxPoint;
				minPoint.x = ballRect.x;
				minPoint.y = ballRect.y;
				maxPoint.x = ballRect.x + ballRect.width;
				maxPoint.y = ballRect.y + ballRect.height;
				cvRectangle(images.camera, minPoint, maxPoint, CV_RGB(255, 128, 0));

				// 距離
				cvDrawText(images.camera, minPoint, "%3.2fm", data.ball.raw.distance);
			}
		}
		// 見つからない
		else {

		}

	}
	// 解放(シーケンスとストレージ絶対解放！！)
	//cvRelease((void**)&contour);
	cvReleaseMemStorage(&child_contourStorage);
	cvReleaseMemStorage(&contourStorage);


}
