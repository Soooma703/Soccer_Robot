#include "./vision.h"

// --------------------------------------------------------------------------
// Vision::detectBall(データ)
// ボール位置を計算
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::detectBall(Data &data)
{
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
	//cvMorphologyEx(images.ball, images.ball, NULL, NULL, CV_MOP_OPEN);
	//cvMorphologyEx(images.ball, images.ball, NULL, NULL, CV_MOP_CLOSE);

	// 輪郭を抽出
	// CV_RETR_EXTERNAL:最も外側の輪郭のみ抽出
	// CV_CHAIN_APPROX_SIMPLE：
	//cvFindContours(images.ball, contourStorage, &contour, sizeof(CvContour), CV_RETR_EXTERNAL, CV_CHAIN_APPROX_SIMPLE);
	//contour = cvCreateSeq(CV_SEQ_POLYGON, sizeof(CvSeq), sizeof(CvPoint), contourStorage);
	cvFindContours(images.ball, child_contourStorage, &contour, sizeof(CvContour), CV_RETR_EXTERNAL, CV_CHAIN_APPROX_NONE);


	/*以下コメントアウト*/
	//// 輪郭座標取得を取得し、クリック座標と比較
	//CvPoint* contour_point;	// 輪郭座標
	//CvMoments contour_moments;	// 輪郭重心
	//int contour_itelater;	// 輪郭シーケンスのインデックス
	//for (contour_itelater = 0; contour_itelater < contour->total; contour_itelater++){
	//	
	//	//contour_point = CV_GET_SEQ_ELEM(CvPoint, contour, contour_itelater);

	//	// 重心を求める
	//	cvMoments(contour, &contour_moments, 1);
	//	int my = (int)(contour_moments.m01 / contour_moments.m00);
	//	int mx = (int)(contour_moments.m10 / contour_moments.m00);
	//	
	//	// クリック座標と重心のピクセル距離が一定値以内
	//	int x_dis = data.click_pos.x - mx, y_dis = data.click_pos.y - my;
	//	if (20 >sqrt(x_dis * x_dis+ y_dis * y_dis))
	//		break;
	//	contour = contour->h_next;
	//}
	//
	///*for (int i = 0; i < contour_itelater; i++){
	//	contour = contour->h_next;
	//}*/

	//// クリック座標と近い輪郭のみを新しくCvSeqに格納し、描画
	////CV_GET_SEQ_ELEM(CvPoint, contour, contour_itelater);
	//
	//IplImage *MaskforInline, *MaskforOutline;
	//MaskforInline = cvCreateImage(cvSize(images.ball->width, images.ball->height), images.ball->depth, images.ball->nChannels);
	//MaskforOutline = cvCreateImage(cvSize(images.ball->width, images.ball->height), images.ball->depth, images.ball->nChannels);
	//cvZero(MaskforInline); 
	//cvZero(MaskforOutline);
	//cvNot(MaskforOutline, MaskforOutline);

	//cvDrawContours(MaskforInline, contour, CV_RGB(255, 255, 255), CV_RGB(255, 255, 255), -1, CV_FILLED);
	//cvDrawContours(MaskforOutline, contour, CV_RGB(0, 0, 0), CV_RGB(0, 0, 0), -1, CV_FILLED);

	//cvShowImage("Inline", MaskforInline);
	//cvShowImage("Outline", MaskforOutline);

	//for (int i = 0; i < contour_itelater; i++){
	//	contour = contour->h_prev;
	//}

	/* 楕円検出 */
	//for (int i = 0; i < contour->total; ++i){
	//	size_t count = contour[i].total;
	//	if (count < 150 || count > 1000) continue; // (小さすぎる||大きすぎる)輪郭を除外

	//	cv::Mat pointsf;
	//	
	//}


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
		double dist = CV_IMAGE_ELEM(images.balldistance, float, boundingRect.y, boundingRect.x);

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
		cvMinMaxLoc(images.balldistance, &min, NULL, NULL, NULL, images.ball);
		ball.distance = min;
		cvMinMaxLoc(images.angle, &min, &max, NULL, NULL, images.ball);
		ball.angle = muAngleBetween(min, max);

		// 重心を求める
		CvMoments moments;
		cvMoments(images.ball, &moments, 1);
		int my = (int)(moments.m01 / moments.m00);
		int mx = (int)(moments.m10 / moments.m00);
		//ball.distance = CV_IMAGE_ELEM(images.balldistance, float, my, mx);
		ball.angle = CV_IMAGE_ELEM(images.ballangle, float, my, mx);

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


#define LOCALEST 0
		// 位置
		Position pos, local_pos;
		// オドメトリによりボール位置修正
		/*local_pos.x = ball.distance * cos(ball.angle)
		+ 1.0*(data.odometry.velocity * cos(data.position.angle + data.odometry.angle) * data.loopTime * 0.001);
		local_pos.y = ball.distance * sin(ball.angle)
		+ 1.0*(data.odometry.velocity * sin(data.position.angle + data.odometry.angle) * data.loopTime * 0.001);
		local_pos.z = height;*/

#if LOCALEST
		/*正面がx軸*/
		/*local_pos.x = ball.distance * cos(ball.angle);
		local_pos.y = ball.distance * sin(ball.angle);
		local_pos.z = height;
		*/
		// オドメトリによりボール位置修正
		local_pos.x = ball.distance * cos(ball.angle)
			+ 2.0*(data.odometry.velocity * cos(data.position.angle + data.odometry.angle) * data.loopTime * 0.001);
		local_pos.y = ball.distance * sin(ball.angle)
			+ 2.0*(data.odometry.velocity * sin(data.position.angle + data.odometry.angle) * data.loopTime * 0.001);
		local_pos.z = height;
#else

		pos.x = data.position.x + ball.distance * cos(ball.angle + data.position.angle);
		pos.y = data.position.y + ball.distance * sin(ball.angle + data.position.angle);
		pos.z = height;
#endif
		// 前フレームで見えていなかったらフィルタをリセット
		if (data.ball.raw.distance < 0.0) kalmanBall.setState(pos.x, pos.y, pos.z);
		//if (data.ball.raw.distance < 0.0) kalmanBall.setState(local_pos.x, local_pos.y, local_pos.z);

		// ボールが近いときは誤差を大目に見る
		//cvSetIdentity(kalmanBall.kalman->measurement_noise_cov, cvRealScalar(0.1));

		// カルマンフィルタによる予測
#if LOCALEST
		const float *prediction = kalmanBall.predict(local_pos.x, local_pos.y, local_pos.z);
#else
		const float *prediction = kalmanBall.predict(pos.x, pos.y, pos.z);
#endif
		// 生データを保存
		data.ball.raw.distance = ball.distance;
		data.ball.raw.angle = ball.angle;

		// 位置・速度
#if LOCALEST
		pos.x = data.position.x + prediction[0] * cos(data.position.angle) - prediction[1] * sin(data.position.angle);
		pos.y = data.position.y + prediction[0] * sin(data.position.angle) + prediction[1] * cos(data.position.angle);
		pos.z = prediction[2];
		data.ball.speed.x = (prediction[3] * cos(data.position.angle) - prediction[4] * sin(data.position.angle)) / (data.loopTime * 0.001);
		data.ball.speed.y = (prediction[3] * sin(data.position.angle) + prediction[4] * cos(data.position.angle)) / (data.loopTime * 0.001);
		data.ball.speed.z = prediction[5] / (data.loopTime * 0.001);
#else
		pos.x = prediction[0];
		pos.y = prediction[1];
		pos.z = prediction[2];
		data.ball.speed.x = prediction[3] / (data.loopTime * 0.001);
		data.ball.speed.y = prediction[4] / (data.loopTime * 0.001);
		data.ball.speed.z = prediction[5] / (data.loopTime * 0.001);
#endif
		data.ball.speed.norm = muNorm(data.ball.speed);
		data.ball.speed.theta = muTheta(data.ball.speed);
		//printf("BALL_SPEEEEDD : %f", data.ball.speed.norm);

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
		// 生データ初期化
		data.ball.raw.distance = -1.0;
		data.ball.raw.angle = 0.0;

		// 少しの間だけ予測
		if (muGetTickCount() - data.ball.time < 300) {
			data.ball.position.x += data.ball.speed.x * data.loopTime * 0.001;
			data.ball.position.y += data.ball.speed.y * data.loopTime * 0.001;
			data.ball.position.z += data.ball.speed.z * data.loopTime * 0.001;
			data.ball.distance = muDistance(data.position, data.ball.position);
			data.ball.angle = muAngle(data.position, data.ball.position, data.position.angle);
		}
		// 予測できない
		else {
			// 仲間の情報を取得
			Position team;
			for (int i = 0; i < MAX_ROBOT_NUM; i++) {
				if (data.teammates[i].available) {
					if (data.teammates[i].ball.raw.distance > 0.0) {
						double weight = exp(-data.teammates[i].ball.raw.distance);
						team.x += weight * (data.teammates[i].position.x + data.teammates[i].ball.raw.distance * cos(data.teammates[i].ball.raw.angle + data.teammates[i].position.angle));
						team.y += weight * (data.teammates[i].position.y + data.teammates[i].ball.raw.distance * sin(data.teammates[i].ball.raw.angle + data.teammates[i].position.angle));
						team.confidence += weight;
					}
				}
			}

			// 仲間がいる
			if (team.confidence > 0.0) {

				data.ball = Object();

				/////仲間のボール位置を信用しすぎるからきりました/////
				// ボール位置を共有
				//data.ball.position.x  = team.x / team.confidence;   //「見える…
				//data.ball.position.y  = team.y / team.confidence;   //　私にも見えるぞ！」
				//data.ball.position.z  = 0.0;
				//data.ball.speed.x     = 0.0;
				//data.ball.speed.y     = 0.0;
				//data.ball.speed.z     = 0.0;
				//data.ball.speed.norm  = muNorm(data.ball.speed);
				//data.ball.speed.theta = muTheta(data.ball.speed);
				//data.ball.distance    = muDistance(data.position, data.ball.position);
				//data.ball.angle       = muAngle(data.position, data.ball.position, data.position.angle);
				/////仲間のボール位置を信用しすぎるからきりました/////
			}
			// 仲間がいない
			else data.ball = Object();
		}
	}

	// Z座標は常に0.0以上
	if (data.ball.position.z < 0.0) data.ball.position.z = 0.0;

	// 解放(シーケンスもストレージもどっちも必要)
	cvReleaseMemStorage(&child_contourStorage);
	cvReleaseMemStorage(&contourStorage);
	//cvRelease((void**)&contour);
	//cvRelease((void**)&maxContour);

}