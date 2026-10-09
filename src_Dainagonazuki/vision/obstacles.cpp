#include "./vision.h"
#include "math.h"

#define KEEP 0



// --------------------------------------------------------------------------
// Vision::detectObstacles(データ)
// 障害物を検出
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::detectObstacles(Data &data)
{
	vector<Obstacle> obstacles;

	//
	CvSeq *contour = NULL;
	CvMemStorage *contourStorage = cvCreateMemStorage();

	//ストレージに処理中のゴミが溜まるため子ストレージを作ってます！（消すとたまにプログラムが落ちるバグが出る）
	CvMemStorage *child_contourStorage = cvCreateChildMemStorage(contourStorage);

	// Oキーで表示/非表示
	static int show = 0;
	if (muKeyPush('O')) show ^= 1;

	// フィールドとの論理積
	cvAnd(images.black, images.field, images.obstacles);


	// 縮小・膨張
	// 回数を1回に変更　（2017/05/04 Takemura)
	cvMorphologyEx(images.obstacles, images.obstacles, NULL, NULL, CV_MOP_CLOSE, 1);


	// エッジとの論理積
	//cvDilate(images.obstacles, images.obstacles);
	//cvAnd(images.obstacles, images.edges, images.obstacles);

	// 輪郭を抽出
	cvFindContours(images.obstacles, child_contourStorage, &contour, sizeof(CvContour), CV_RETR_EXTERNAL, CV_CHAIN_APPROX_SIMPLE);
	//cvDrawContours(images.obstaclestest, contour, cvScalarAll(255), cvScalarAll(255), 1, CV_FILLED);


	// 初期化
	cvZero(images.obstacles);

	//// 以前の障害物
	//for (int i = 0; i < MAX_OBSTACLE_NUM; i++) {
	//	// 障害物が見えていた
	//	if (data.obstacles[i].distance > 0.0) {
	//		// 最後に見てから1秒間は存在すると仮定
	//		if (muGetTickCount() - data.obstacles[i].time < 1000) {
	//			Obstacle tmp;
	//			tmp.position.x = data.obstacles[i].position.x + data.obstacles[i].speed.x * data.loopTime * 0.001;
	//			tmp.position.y = data.obstacles[i].position.y + data.obstacles[i].speed.y * data.loopTime * 0.001;
	//			tmp.distance = data.obstacles[i].distance + 2.5;    // 分散を大きくするため
	//			//tmp.distance = data.obstacles[i].distance + data.obstacles[i].speed.norm * (muGetTickCount() - data.obstacles[i].time) * 0.001;
	//			tmp.label = data.obstacles[i].label;
	//			tmp.fromTM = data.obstacles[i].fromTM;
	//			tmp.time = data.obstacles[i].time;
	//			obstacles.push_back(tmp);
	//		}
	//	}
	//}

	// 障害物の検出
	while (contour) {	//contourが存在する間loop

		//contourの寸法を矩形で取得
		CvRect boundingRect = cvBoundingRect(contour);
		double size = fabs(cvContourArea(contour, CV_WHOLE_SEQ));

		// 障害物っぽい
		if (size > 30.0) {

			double min, max;

			// 描画
			cvDrawContours(images.obstacles, contour, cvScalarAll(255), cvScalarAll(255), 0, CV_FILLED);
			//cvDrawContours(images.obstaclestest, contour, cvScalarAll(255), cvScalarAll(255), 0, CV_FILLED);

			/*以下新式*/
			// 障害物
			Obstacle tmp;


			// 距離/角度
			//double min, max;
			cvMinMaxLoc(images.distance, &min, NULL, NULL, NULL, images.obstacles);

			// 遠い障害物は無視
			if (min > OBS_RANGE){
				contour = contour->h_next;
				continue;
			}
			else{
				tmp.distance = min; //現在のcontourに対する最小距離を取得
			}

			// 角度
			cvMinMaxLoc(images.angle, &min, &max, NULL, NULL, images.obstacles);
			tmp.angle = muAngleBetween(min, max);
			//printf("max:%f   min:%f         \n", max, min );
			//cvShowImage("OBS", images.obstacles);
			//printf("tempangle=%lf\n",tmp.angle);
			// 障害物の幅算出
			Vector rightend, leftend;
			rightend.x = (tmp.distance + 0) * cos(min);
			rightend.y = (tmp.distance + 0) * sin(min);
			leftend.x = (tmp.distance + 0) * cos(max);
			leftend.y = (tmp.distance + 0) * sin(max);
			tmp.width = muDistance(rightend.x, rightend.y, leftend.x, leftend.y);

			// 初期化
			cvZero(images.obstacles);

			/*//旧式
			// ROIを設定
			cvSetImageROI(images.distance, boundingRect);
			cvSetImageROI(images.angle, boundingRect);

			// 障害物
			Obstacle tmp;

			// 距離
			cvMinMaxLoc(images.distance, &min, &max);
			tmp.distance = min;
			//printf("\nTMP = %f", tmp.distance);


			// 角度
			cvMinMaxLoc(images.angle, &min, &max);
			tmp.angle = muAngleBetween(min, max);
			*/
			/*試験運用*/
			// 幅がロボット規定サイズより大きければ2台以上の障害物(+0.1は要調整)
			if (tmp.width > OBS_WIDTH + 0.1){

				int obsnum = (int)(tmp.width / (double)OBS_WIDTH) + 1;

				// 各障害物までの距離
				scanObstacles(data, tmp, (float)min, (float)max);

				for (int i = 0; i < obsnum; i++){
					// 

					// 距離、角度、幅
					tmp.distance = obslines[i].distance;
					tmp.angle = obslines[i].angle;
					tmp.width = tmp.width;/// (double)obsnum;


					// 位置
					tmp.position.x = data.position.x + tmp.distance * cos(tmp.angle + data.position.angle);
					tmp.position.y = data.position.y + tmp.distance * sin(tmp.angle + data.position.angle);

					// フィールド外の障害物は無視
					if (FIELD_HEIGHT / 2.0 + OBS_OUTSIDE < abs(tmp.position.x) || FIELD_WIDTH / 2.0 + OBS_OUTSIDE < abs(tmp.position.y)){
						//break;
						continue; //forのtopに戻る
					}

					// 生データ
					tmp.raw.distance = tmp.distance;
					tmp.raw.angle = tmp.angle;

					// 時間
					tmp.time = muGetTickCount();

					// 味方からの情報
					tmp.fromTM = 0;

					// 登録
					obstacles.push_back(tmp);
				}
			}
			else{
				/*試験ここまで*/

				// 位置
				tmp.position.x = data.position.x + tmp.distance * cos(tmp.angle + data.position.angle);
				tmp.position.y = data.position.y + tmp.distance * sin(tmp.angle + data.position.angle);

				// フィールド外の障害物は無視
				if (FIELD_HEIGHT / 2.0 + OBS_OUTSIDE < abs(tmp.position.x) || FIELD_WIDTH / 2.0 + OBS_OUTSIDE < abs(tmp.position.y)){
					contour = contour->h_next;
					continue;
				}

				// 生データ
				tmp.raw.distance = tmp.distance;
				tmp.raw.angle = tmp.angle;

				// 時間
				tmp.time = muGetTickCount();

				// 味方からの情報
				tmp.fromTM = 0;

				// 登録
				obstacles.push_back(tmp);
			}



			// デバグ用ウィンドウ表示
			// 障害物表示
			//
			if (data.debug && show) {
				cvDrawContours(images.camera, contour, CV_RGB(255, 0, 0), CV_RGB(255, 0, 0), 0);

				CvPoint minPoint;
				minPoint.x = boundingRect.x;
				minPoint.y = boundingRect.y;
				//cvDrawText(images.camera, minPoint, "%2.2fm", tmp.distance);
				minPoint.x += 10;
				minPoint.y += 10;
				//cvDrawText(images.camera, minPoint, "%1.3fm", tmp.width);
			}
			// ROIを戻す
			cvResetImageROI(images.distance);
			cvResetImageROI(images.angle);
		}
		else {};

		contour = contour->h_next; //次のcontourポインタへ進めてwhileのtopへ
	}

	// メモリ開放
	cvRelease((void **)&contour);
	cvReleaseMemStorage(&child_contourStorage);
	cvReleaseMemStorage(&contourStorage);




	// 障害物情報初期化
	for (int i = 0; i < MAX_OBSTACLE_NUM; i++) data.obstacles[i] = Obstacle();

	///今は使わないでおく///moeko20170620
	//// 味方のデータ
	//for (int i = 0; i < MAX_ROBOT_NUM; i++) {
	//	if (data.teammates[i].available) {
	//		/*Obstacle tmp;
	//		tmp.teammate = 1;
	//		tmp.position.x = data.teammates[i].position.x + data.teammates[i].speed.x * data.loopTime * 0.001;
	//		tmp.position.y = data.teammates[i].position.y + data.teammates[i].speed.y * data.loopTime * 0.001;
	//		tmp.distance = muDistance(data.position, tmp.position);
	//		tmp.time = data.teammates[i].time;
	//		tmp.fromTM = 1;
	//		obstacles.push_back(tmp);*/

	//		const float th = 3.0;
	//		//// 自分から遠いかつ味方に近い障害物情報は受け入れる
	//		for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
	//			if (data.teammates[i].obstacles[j].raw.distance > 0.0 && data.teammates[i].obstacles[j].raw.distance < 3.0) {
	//				if (muDistance(data.position, data.teammates[i].obstacles[j].position) > th){
	//					Obstacle obs;
	//					obs.position.x = data.teammates[i].obstacles[j].position.x;
	//					obs.position.y = data.teammates[i].obstacles[j].position.y;
	//					obs.distance = muDistance(data.position, obs.position);
	//					obs.time = data.teammates[i].time;
	//					obs.fromTM = 1;
	//					obstacles.push_back(obs);
	//				}
	//				//printf("team%d  (%f, %f)\n", data.teammates[i].id, data.teammates[i].obstacles[j].position.x, data.teammates[i].obstacles[j].position.y);
	//			}
	//		}
	//	}
	//}

	// 障害物がありますよ
	if (!obstacles.empty()) {
		// 障害物の数
		const int size = (int)obstacles.size();

		// ラベル初期化
		int labels[LABEL_NUM] = { 0 };
		for (int i = 0; i < size; i++) {
			if (obstacles[i].label) labels[obstacles[i].label - 1] = 1;
		}

		// ラベリング
		for (int i = 0; i < size; i++) {
			// ラベルがまだない
			if (!obstacles[i].label) {
				// 空いてるラベルを探して
				for (int j = 0; j < LABEL_NUM; j++) {
					// 貼る
					if (!labels[j]) {
						obstacles[i].label = j + 1;
						labels[j] = 1;
						break;
					}
				}
			}

			// 類似度を計算
			if (i < size - 1) {
				for (int j = i + 1; j < size; j++) {
					// 距離
					double distance = muDistance(obstacles[i].position, obstacles[j].position);

					// 標準偏差(けっこう適当)
					double sigma = sqrt(pow2(0.2 * obstacles[i].distance) + pow2(0.2 * obstacles[j].distance));
					//printf("DIS = %f,  SIG = %f\n", distance, sigma);
					// なんか同じっぽい
					if (distance < sigma || 10 * RAD_TO_DEG < muAngleDifference(obstacles[j].angle, obstacles[i].angle)) {
						// 同じラベルを設定
						if (!obstacles[j].label) obstacles[j].label = obstacles[i].label;
					}
				}
			}
		}

		// クラスタを結合
		for (int i = 0; i < size; i++) {
			double sum_x = 0.0, sum_y = 0.0, sum_dx = 0.0, sum_dy = 0.0, sum_w = 0.0;
			for (int j = 0; j < size; j++) {
				// 同じラベルの障害物が見つかった
				if (obstacles[i].label == obstacles[j].label) {
					// クラスタの代表以外は初期化してスキップ
					if (i > j) {
						obstacles[i] = Obstacle();
						break;
					}

					// 重み付き平均
					double weight = exp(-obstacles[j].distance);
					sum_x += weight * obstacles[j].position.x;
					sum_y += weight * obstacles[j].position.y;
					sum_w += weight;
					obstacles[i].position.x = sum_x / sum_w;
					obstacles[i].position.y = sum_y / sum_w;

					// 可視オブジェクトかな？
					if (obstacles[j].raw.distance > 0.0) {
						obstacles[i].raw = obstacles[j].raw;
						obstacles[i].time = obstacles[j].time;
					}

					// 味方かな？
					if (obstacles[j].teammate) {
						obstacles[i].teammate = obstacles[j].teammate;
						obstacles[i].time = obstacles[j].time;
					}
				}
			}
		}


		// 見方の情報含めた障害物の数
		const int whole_size = ((int)obstacles.size() < MAX_WHOLE_OBSTACLE_NUM) ? (int)obstacles.size() : MAX_WHOLE_OBSTACLE_NUM;

		// 敵味方判別
		for (int i = 0; i < whole_size; i++){
			for (int j = 0; j < MAX_ROBOT_NUM; j++){
				// 障害物位置と味方位置が近ければ「味方」
				double me2teamdis = muDistance(data.position, data.teammates[j].position);
				double me2teamang = muAngleDifference(data.position.angle, data.teammates[j].angle);
				if (fabs(me2teamdis - data.obstacles[i].distance) < 0.5 && fabs(me2teamang) < 5){
					obstacles[i].teammate = 1;
				}
				else
					obstacles[i].teammate = 0;

				/*if (0.6 > muDistance(obstacles[i].position, data.teammates[j].position)){
				obstacles[i].teammate = 1;
				break;
				}
				else
				obstacles[i].teammate = 0;*/
			}
		}

		//// 同じ敵っぽい
		//for (int i = 0; i < whole_size; i++){
		//	if (obstacles[i].distance > 0){
		//		for (int j = i; j < MAX_ROBOT_NUM; j++){
		//			// 
		//			if (0.5 > muDistance(obstacles[i].position, data.teammates[j].position)){
		//				obstacles[j] = Obstacle();
		//				break;
		//			}
		//		}
		//	}
		//}

		//// カルマンフィルタ
		//static int lastLabels[LABEL_NUM];
		//for (int i = 0; i < size; i++) {
		//    if (obstacles[i].distance > 0.0) {
		//        // ラベル番号
		//        int j = obstacles[i].label - 1;

		//        // 使われていないフィルタはリセット
		//        if (!lastLabels[j]) kalmanObstacles[j].setState(obstacles[i].position.x, obstacles[i].position.y);

		//        // カルマンフィルタによる予測
		//        const float *prediction = kalmanObstacles[j].predict(obstacles[i].position.x, obstacles[i].position.y);
		//        obstacles[i].position.x = prediction[0];
		//        obstacles[i].position.y = prediction[1];
		//        obstacles[i].speed.x = prediction[2] / (data.loopTime * 0.001);
		//        obstacles[i].speed.y = prediction[3] / (data.loopTime * 0.001);
		//    }
		//}
		//for (int i = 0; i < LABEL_NUM; i++) lastLabels[i] = labels[i];




		// バッファを確保
		int num = 0;
		Obstacle *buf = new Obstacle[whole_size];

		// ソート用バッファに格納
		for (int i = 0; i < whole_size; i++) {
			// 障害物情報をコピー
			if (obstacles[i].distance > 0.0) {
				buf[num].teammate = obstacles[i].teammate;
				buf[num].label = obstacles[i].label;
				buf[num].time = obstacles[i].time;
				buf[num].raw = obstacles[i].raw;
				buf[num].position.x = obstacles[i].position.x;
				buf[num].position.y = obstacles[i].position.y;
				buf[num].speed.x = obstacles[i].speed.x;
				buf[num].speed.y = obstacles[i].speed.y;
				buf[num].speed.norm = muNorm(buf[num].speed);
				buf[num].speed.theta = muTheta(buf[num].speed);
				buf[num].distance = muDistance(data.position, buf[num].position);
				buf[num].angle = muAngle(data.position, buf[num].position, data.position.angle);
				buf[num].fromTM = obstacles[i].fromTM;
				buf[num].width = obstacles[i].width;
				num++;
		}
			// 無効な値を代入
			else buf[i].distance = DBL_MAX;
	}

		// 近い順にソート
		for (int i = 0; i < num - 1; i++) {
			for (int j = num - 1; j > i; j--) {
				if (buf[j - 1].distance > buf[j].distance) swap(buf[j], buf[j - 1]);
			}
		}

#if KEEP == 0
		// 遠すぎる障害物を除外
		for (int i = 0; i < whole_size; i++) {
			if (buf[i].distance > 10.0/*4.0*/) buf[i].distance = -1.0;
		}
		
		// 障害物情報を代入
		for (int i = 0; i < whole_size; i++) {
			if (i < MAX_WHOLE_OBSTACLE_NUM && buf[i].distance > 0.0) {
				data.obstacles[i] = buf[i];
			}
		}
#elif KEEP == 1
		/*
		Obstacle temp_angle;
		vector<Obstacle> data_sortAngle;
		// 障害物情報を出力
		for (int i = 0; i < whole_size; i++) {
			if ( i < MAX_WHOLE_OBSTACLE_NUM && buf[i].distance > 0.0) {
				data.obstacles[i] = buf[i];

				//minamizaki20170709_for keep
				data_sortAngle.push_back(data.obstacles[i]);
			}
		}

		//minamizaki20170709_for keep_角度の小さい順にソート
		for (int i = 0; i < data_sortAngle.size() - 1; i++){
			for (int j = i + 1; j < data_sortAngle.size(); j++){
				if (data_sortAngle[i].angle > data_sortAngle[j].angle){
					temp_angle = data_sortAngle[i];
					data_sortAngle[i] = data_sortAngle[j];
					data_sortAngle[j] = temp_angle;
				}
			}
		}
		data_sortAngle.push_back(data_sortAngle[1]);
		for (int i = 0; i < data_sortAngle.size() - 1; i++) {
			printf("data_sortAngle[%d] = %5.2lf", i, data_sortAngle[i].angle);
			printf("culangle_sort[%d] = %5.2lf\n", i, muAngleDifference(data_sortAngle[i].angle, data_sortAngle[i + 1].angle));
		}
		*/

		
		vector<double> data_sortAngle;
		vector<double> data_sortDistance;
		double temp_angle , temp_distance;
		// 障害物情報を出力
		for (int i = 0; i < whole_size; i++) {
			if (i < MAX_WHOLE_OBSTACLE_NUM && buf[i].distance > 0.0) {
				data.obstacles[i] = buf[i];

				//minamizaki20170709_for keep
				if (data.obstacles[i].angle != 0.0){
					data_sortAngle.push_back(data.obstacles[i].angle);
					data_sortDistance.push_back(data.obstacles[i].distance);
				}

			}
		}

		//minamizaki20170709_for keep_角度の小さい順にソート
		for (int i = 0; i < data_sortAngle.size() - 1; i++){
			for (int j = i + 1; j < data_sortAngle.size(); j++){
				if (data_sortAngle[i] > data_sortAngle[j]){
					temp_angle = data_sortAngle[i];
					data_sortAngle[i] = data_sortAngle[j];
					data_sortAngle[j] = temp_angle;

					temp_distance = data_sortDistance[i];
					data_sortDistance[i] = data_sortDistance[j];
					data_sortDistance[j] = data_sortDistance[i];
				}
			}
		}
		data_sortAngle.push_back(data_sortAngle[0]);
		for (int i = 0; i < data_sortAngle.size(); i++) {
			printf("data_sortAngle[%d] = %5.2lf", i, data_sortAngle[i]);
			if (i < data_sortAngle.size() - 2  ){
				printf("culangle_sort[%d] = %5.2lf", i, fabs(data_sortAngle[i] - data_sortAngle[i+1]) );
			}
			if (i == data_sortAngle.size() - 1){
				printf("culangle_sort[%d] = %5.2lf", i, 2 * M_PI - fabs(data_sortAngle[i] - data_sortAngle[i + 1]));
			}
			printf("\n");
		}

#endif
		// デバッグ用
		//for (int i = 0; i < MAX_ROBOT_NUM; i++){
		//	//printf("team%d = %d\n", data.teammates[i].id, data.teammates[i].available);
		//	printf("obs%d  (%2.2f, %2.2f)\n", i, obstacles[i].position.x, obstacles[i].position.y);
		//}

		// バッファ解放 
		delete[] buf;
		obstacles.clear();
	}
}

// --------------------------------------------------------------------------
// Vision::scanObstacles(データ)
// 障害物スキャンライン
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::scanObstacles(Data &data, Obstacle &tmp, float minang, float maxang)
{
	const int minLen = (int)(MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.30);
	const int maxLen = (int)(MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.95);

	// Uキーで表示/非表示
	static int show = 0;
	if (muKeyPush('U')) show ^= 1;

	// フィールドとの論理積
	cvAnd(images.black, images.field, images.lines);

	// スキャンラインの長さ
	int start = (int)(minLen);
	int end = (int)(maxLen);

	// 				
	int obsnum = (int)(tmp.width / (double)OBS_WIDTH) + 1;

	// スキャンライン走査
	for (int j = 0; j < obsnum; j++) {

		// 障害物の角度
		//double angle = minang + ((muAngleDifference(maxang, minang) - 0.2) / (obsnum - 1)) * j + 0.08;
		double angle = minang + (muAngleDifference(maxang, minang) / (obsnum + 2)) * (2 * j + 1);

		//printf("OBSNUM[%d]  ,%d  [min %f  max %f], +angle[%f rad]      \n", obsnum, j, maxang, minang, angle);

		// スキャンライン角度
		double theta = -(angle + M_PI / 2.0);

		// 初期化
		obslines[j].distance = -1.0;
		obslines[j].angle = 0.0;

		// ここから白線検出


		// 始めから終わりまで
		for (int l = start; l < end; l++) {
			// スキャン点
			CvPoint scanline;
			scanline.x = (int)(l * cos(theta) + images.center.x);
			scanline.y = (int)(l * sin(theta) + images.center.y);
			uchar black = CV_IMAGE_ELEM(images.lines, uchar, scanline.y, scanline.x);

			// 緑領域チェック用
			CvPoint greenPoint;
			greenPoint.x = (int)((l - 1) * cos(theta) + images.center.x);
			greenPoint.y = (int)((l - 1) * sin(theta) + images.center.y);
			uchar green = CV_IMAGE_ELEM(images.green, uchar, greenPoint.y, greenPoint.x);

			// スキャンライン表示
			if (data.debug && show) cvCircle(images.camera, scanline, 0, CV_RGB(128, 128, 128));

			// 緑→白の部分が見つかった
			if (black > 0 && obslines[j].distance < 0.0) {
				CvPoint DePoint;

				DePoint.x = scanline.x - 20;
				DePoint.y = scanline.y;

				// 検出した障害物を表示
				obslines[j].angle = CV_IMAGE_ELEM(images.angle, float, scanline.y, scanline.x);
				obslines[j].distance = CV_IMAGE_ELEM(images.distance, float, scanline.y, scanline.x);


				// 表示
				if (data.debug && show) {
					cvCircle(images.camera, scanline, 2, CV_RGB(0, 0, 255));
					// 障害物との距離を表示
					cvDrawText(images.camera, DePoint, "%2.2fm", obslines[j].distance);
				}
				else{
					break;
				}
			}
		}
	}
}

//void Vision::scanObstacles(Data &data)
//{
//	const int minLen = MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.30;
//	const int maxLen = MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.95;
//
//	// Uキーで表示/非表示
//	static int show = 0;
//	if (muKeyPush('U')) show ^= 1;
//
//	// フィールドとの論理積
//	cvAnd(images.black, images.field, images.lines);
//
//	// 膨張
//	//cvDilate(images.lines, images.lines);
//
//	// エッジとの論理積
//	//cvAnd(images.lines, images.edges, images.lines);
//
//	// ここから白線検出
////	for (int i = 0; i < LAYER_NUM; i++) {
//	for (int i = 0; i < 1; i++) {
//		// スキャンライン数
////		int lineNum = LINE_NUM;
//		int obsnum = 2;
//
//		// 角度の変化
////		double theta_k = (2.0 * M_PI) / lineNum;
//
//
//		// 始点･終点
////		int start = (int)(minLen + (i + 0) * (maxLen - minLen) / LAYER_NUM);
////		int end = (int)(minLen + (i + 1) * (maxLen - minLen) / LAYER_NUM);
//		int start = (int)(minLen + (i + 0) * (maxLen - minLen));
//		int end = (int)(minLen + (i + 1) * (maxLen - minLen));
//
//		// スキャンラインを走査
////		for (int j = 0; j < lineNum; j++) {
//		for (int j = 0; j < obsnum; j++) {
//			// i層j番目のスキャンライン
//			int k = obsnum * i + j;
//
//			// スキャンライン角度
//			double theta = -(j * theta_k + M_PI / 2.0);
//
//			// 初期化
//			lines[k].distance = -1.0;
//			lines[k].angle = 0.0;
//
//			// 始めから終わりまで
//			for (int l = start; l < end; l++) {
//				// スキャン点
//				CvPoint scanline;
//				scanline.x = (int)(l * cos(theta) + images.center.x);
//				scanline.y = (int)(l * sin(theta) + images.center.y);
//				uchar black = CV_IMAGE_ELEM(images.lines, uchar, scanline.y, scanline.x);
//
//				// 緑領域チェック用
//				CvPoint greenPoint;
//				greenPoint.x = (int)((l - 1) * cos(theta) + images.center.x);
//				greenPoint.y = (int)((l - 1) * sin(theta) + images.center.y);
//				uchar green = CV_IMAGE_ELEM(images.green, uchar, greenPoint.y, greenPoint.x);
//
//				// スキャンライン表示
//				if (data.debug && show) cvCircle(images.camera, scanline, 0, CV_RGB(128, 128, 128));
//
//				// 緑→白の部分が見つかった
//				if (black > 0 && lines[k].distance < 0.0) {
//					CvPoint DePoint;
//
//					DePoint.x = scanline.x - 20;
//					DePoint.y = scanline.y;
//
//					// 検出した白線を表示
//					lines[k].angle = CV_IMAGE_ELEM(images.angle, float, scanline.y, scanline.x);
//					lines[k].distance = CV_IMAGE_ELEM(images.distance, float, scanline.y, scanline.x);
//
//					// 白線との距離を表示
//					//cvDrawText(images.camera, DePoint, "%4.3fm", lines[k].distance);
//
//					// 表示
//					if (data.debug && show) cvCircle(images.camera, scanline, 2, CV_RGB(0, 0, 255));
//					else break;
//				}
//			}
//		}
//	}
//}

// --------------------------------------------------------------------------
// Vision::detectObstacles(データ)
// 障害物を検出
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::detectBeta_for_pass(Data &data)
{
	CvSeq *contour = NULL;

	CvMemStorage *contourStorage = cvCreateMemStorage();
	CvMemStorage *child_contourStorage = cvCreateChildMemStorage(contourStorage);

	cvMorphologyEx(images.pass, images.buf, NULL, NULL, CV_MOP_OPEN,1);
	cvMorphologyEx(images.buf, images.buf, NULL, NULL, CV_MOP_CLOSE, 2);
	cvAnd(images.buf, images.field, images.passdeg);

	//images.passdeg = cvCloneImage(images.pass);
	// 輪郭を抽出
	cvFindContours(images.passdeg, child_contourStorage, &contour, sizeof(CvContour), CV_RETR_EXTERNAL, CV_CHAIN_APPROX_SIMPLE);

	// 初期化
	cvZero(images.passdeg);
	double angle_temp;
	double angle_min;
	angle_min = 4.0;


	//cvNamedWindow("pass");
	// 障害物の検出
	while (contour) {

		//面積
		//CvRect boundingRect = cvBoundingRect(contour);
		//double size = fabs(cvContourArea(contour, CV_WHOLE_SEQ));

		//if (size > 4){

		// 描画
		cvDrawContours(images.passdeg, contour, cvScalarAll(255), cvScalarAll(255), 0, CV_FILLED);

		CvMoments moments;
		cvMoments(images.passdeg, &moments, 1);
		int my = (int)(moments.m01 / moments.m00);
		int mx = (int)(moments.m10 / moments.m00);

		//printf("x=%d y=%d\n", mx, my);
		double dx, dy;
		//中心と物体の角度を計算
		dx = 119.0 - (double)mx;
		dy = 119.0 - (double)my;
		angle_temp = atan2(dx, dy);

		if (abs(angle_min) > abs(angle_temp)) angle_min = angle_temp;

		//contour = NULL;
		contour = contour->h_next;
		cvZero(images.passdeg);
		
		//}
	}

	cvRelease((void **)&contour);
	cvReleaseMemStorage(&child_contourStorage);
	cvReleaseMemStorage(&contourStorage);
	//for (i = 0; i < 4; i++) printf(" %d  tmp.angle = %f\n", i, tmp[i].angle);
	data.passdeg.raw.angle = angle_min;
	//printf("passangle = %lf\n", data.passdeg.raw.angle);

}

/*
///20170708_test
void Vision::detectBeta_for_pass(Data &data)
{
CvSeq *contour = NULL;

CvMemStorage *contourStorage = cvCreateMemStorage();
CvMemStorage *child_contourStorage = cvCreateMemStorage();


cvMorphologyEx(images.pass, images.pass, NULL, NULL, CV_MOP_OPEN);
//cvMorphologyEx(images.pass, images.pass, NULL, NULL, CV_MOP_CLOSE, 3);

images.passdeg = cvCloneImage(images.pass);
// 輪郭を抽出
cvFindContours(images.passdeg, child_contourStorage, &contour, sizeof(CvContour), CV_RETR_EXTERNAL, CV_CHAIN_APPROX_SIMPLE);

// 初期化
cvZero(images.passdeg);
double angle[10];
double angle_min;
angle_min = 4.0;

int i = 0;


//cvNamedWindow("pass");
// 障害物の検出
while (contour) {

//面積
//CvRect boundingRect = cvBoundingRect(contour);
//double size = fabs(cvContourArea(contour, CV_WHOLE_SEQ));

//if (size > 4){

// 描画
cvDrawContours(images.passdeg, contour, cvScalarAll(255), cvScalarAll(255), 0, CV_FILLED);

CvMoments moments;
cvMoments(images.passdeg, &moments, 1);
int my = (int)(moments.m01 / moments.m00);
int mx = (int)(moments.m10 / moments.m00);

printf("x=%d y=%d\n", mx, my);
double dx, dy;
//中心と物体の角度を計算
dx = 119.0 - (double)mx;
dy = 119.0 - (double)my;
angle[i] = atan2(dx, dy);

if (abs(angle_min) > abs(angle[i]) ) angle_min = angle[i];

//contour = NULL;
contour = contour->h_next;
cvZero(images.passdeg);
i++;
//}
}
for (i = 0; i < 4; i++)
printf("i=%d angle = %lf\n", i, angle[i]);

cvRelease((void **)&contour);
cvReleaseMemStorage(&contourStorage);
cvReleaseMemStorage(&child_contourStorage);
//for (i = 0; i < 4; i++) printf(" %d  tmp.angle = %f\n", i, tmp[i].angle);
data.passdeg.raw.angle = angle_min;
printf("passangle = %lf\n", data.passdeg.raw.angle);

}
*/


/*void Vision::detectBeta_for_pass(Data &data)
{
	CvSeq *contour = NULL;
	CvMemStorage *contourStorage = cvCreateMemStorage();

	int x, y;
	uchar p[1];

	//前方10[deg]の画像を作成,論理演算に使用->前方の味方のみ検出
	for (y = 0; y < images.passdeg->height / 2; y++) {
		for (x = 60; x < 180; x++) {
			p[0] = images.passdeg->imageData[images.passdeg->widthStep * y + x];
			images.passdeg->imageData[images.passdeg->widthStep * y + x] = 255;
		}
	}
	//保存
	cvSaveImage("passdegg.png", images.passdeg);
	//論理積
	cvAnd(images.pass, images.passdeg, images.pass);

	//ピンクの認識が悪いので調整
	//cvSmooth(images.pass, images.pass, CV_GAUSSIAN, 3, 3);
	cvMorphologyEx(images.pass, images.pass, NULL, NULL, CV_MOP_OPEN);
	cvMorphologyEx(images.pass, images.pass, NULL, NULL, CV_MOP_CLOSE, 3);
	//cvMorphologyEx(images.pass, images.pass, NULL, NULL, CV_MOP_GRADIENT);
	//cvMorphologyEx(images.pass, images.pass, NULL, NULL, CV_MOP_BLACKHAT);

	// (1)中央にライン
	/*
	x = images.pass->width / 2;
	for (y = 0; y < images.pass->height/2; y++) {
	p[0] = images.pass->imageData[images.pass->widthStep * y + x];
	images.pass->imageData[images.pass->widthStep * y + x] = 255;
	}
	*/
/*
	//塗りつぶす
	//cvDrawContours(images.pass, contour, cvScalarAll(255), cvScalarAll(255), 0, CV_FILLED);
	//輪郭抽出
	//cvFindContours(images.pass, contourStorage, &contour, sizeof(CvContour), CV_RETR_EXTERNAL, CV_CHAIN_APPROX_NONE);

	//白色領域の重心を求める
	CvMoments moments;
	cvMoments(images.pass, &moments, 1);
	int my = (int)(moments.m01 / moments.m00);
	int mx = (int)(moments.m10 / moments.m00);
	//ball.distance = CV_IMAGE_ELEM(images.balldistance, float, my, mx);
	printf("x=%d y=%d\n", mx, my);
	double dx, dy;
	//中心と物体の角度を計算
	dx = 119.0 - (double)mx;
	dy = 119.0 - (double)my;
	data.passdeg.raw.angle = atan2(dx, dy);

	printf("angllpass=%lf\n", data.passdeg.raw.angle);


}
*/



/*/////////////////////////////////////////////////////////////////////////////
	CvSeq *contour = NULL;
	CvMemStorage *contourStorage = cvCreateMemStorage();
	images.pass_clone = cvCloneImage(images.pass);
	IplImage *pass_white_clone = cvCloneImage(images.white);
	IplImage *pass_field_clone = cvCloneImage(images.field);
	int x, y;
	uchar p[1];

	//前方10[deg]の画像を作成,論理演算に使用->前方の味方のみ検出
	for (y = 0; y < images.passdeg->height / 2; y++) {
		for (x = 76; x < 163; x++) {
			p[0] = images.passdeg->imageData[images.passdeg->widthStep * y + x];
			images.passdeg->imageData[images.passdeg->widthStep * y + x] = 255;
		}
	}
	//保存
	cvSaveImage("lines.png", images.lines);
	cvSaveImage("field.png", images.field);
	//論理積
	cvAnd(pass_white_clone, pass_field_clone, pass_white_clone);
	
	cvMorphologyEx(pass_white_clone, pass_white_clone, NULL, NULL, CV_MOP_CLOSE, 4);
	cvSaveImage("lines_clone_b.png", pass_white_clone);

	cvAnd(images.pass_clone, images.passdeg, images.pass_clone);
	cvSub(images.pass_clone, pass_white_clone, images.pass_clone);
	cvSaveImage("goal.png", images.passdeg);

	
	//cvMorphologyEx(images.pass_clone, images.pass_clone, NULL, NULL, CV_MOP_OPEN);
	//cvMorphologyEx(images.pass_clone, images.pass_clone, NULL, NULL, CV_MOP_CLOSE, 3);
	
	
	//白色領域の重心を求める
	CvMoments moments;
	cvMoments(images.pass_clone, &moments, 1);
	int my = (int)(moments.m01 / moments.m00);
	int mx = (int)(moments.m10 / moments.m00);
	//ball.distance = CV_IMAGE_ELEM(images.balldistance, float, my, mx);
	printf("x=%d y=%d\n", mx, my);
	double dx, dy;
	//中心と物体の角度を計算
	dx = 119.0 - (double)mx;
	dy = 119.0 - (double)my;
	data.passdeg.raw.angle = atan2(dx, dy);
	printf("angllpass=%lf\n", data.passdeg.raw.angle);


*////////////////////////////////////////////////////////////////////////





