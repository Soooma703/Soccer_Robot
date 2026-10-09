#include "./vision.h"

// --------------------------------------------------------------------------
// Vision::selfLocalization(データ)
// パーティクルフィルタとRPROP処理による自己位置推定
// 戻り値 なし
// --------------------------------------------------------------------------
void Vision::selfLocalization(Data &data)
{
	// 確認用
	//printf("compass   = %lf \n", data.hardware.compass * RAD_TO_DEG);
	//printf("selfangle = %lf \n", data.position.angle * RAD_TO_DEG);
	//printf("障害物距離　→　%f \n", data.obstacles[0].distance);
	//printf("障害物角度　→　%f \n", data.obstacles[0].angle);
	
	//togo double R_test = muAngle(data.position, data.ball.position);
	//togo double r_test = muLimit2PI(R_test - data.position.angle);
	
	/*printf("R = %lf\n", R_test);
	printf("r = %lf\n", r_test);
	*/
	// 処理時間計測用
	double clock_start, clock_end;
	clock_start = muGetTickCount();
	
	// 変数の初期化
	Position tmp;				  // 推定位置格納用(ピクセル)
	Position tmpPF;				  // PF:推定位置格納用(ピクセル)
	Position position;			  // 推定位置格納用(メートル)
	Position Estimate_visual;	  // 画像で推定した結果(RPROP用)
	Position Estimate_odometry;	  // オドメトリから推定した結果(RPROP用)
	static double spread = 1.0;	  // 拡散係数
	static int spreadflag = 0;	  // 拡散フラグ
	
	double confidence = 0.0;
	double threshold = 0.0;
	
	static int RPROP = 0;		  // RPROPとPFの切り替え用
	static int lastRPROP = 0;
	double E = 0.0, Ex = 0.0, Ey = 0.0, Et = 0.0;
	static double delta_x = 0.1, delta_y = 0.1, delta_t = 0.01;
	static double lastDif_x = 0.0, lastDif_y = 0.0, lastDif_t = 0.0;
	
	// 見えている白線の数
	int lineNum = 0;
	for (int i = 0; i < TOTAL_LINE_NUM; i++) {
		if (lines[i].distance > 0.0 && lines[i].distance < 6.0){
			lineNum++;
		}
	}
	
	//printf("line num = %d\n", lineNum);

	// 動作モデルの適用(PF)
	montecarlo.motionmodelPF(data.loopTime, data.odometry.velocity, data.odometry.omega, data.odometry.angle);
	
	// 手動リセットその1 -Enter-
	if (muKeyPush(VK_RETURN)) {
		montecarlo.reset(data.hardware.compass);
		spread = 1;
		spreadflag = 0;
		RPROP = 0;
	}
	
	/// 手動リセットその2 -サーボスイッチ
#if PF_SERVO_LINK
	static int flag = 0;
	if (!flag && data.hardware.servo_switch == 1) {

		/////When you want to input the position manually, use this
		//montecarlo.servoreset(45, 120, 0, 195, 120, 0, 20);
		/////

		/////Depend on the field size, the position will change automaticaly
		double posServoresetX = 0.0;
		double posServoresetY = 0.0;
		posServoresetX = IMAGE_HALF_HEIGHT - ((FIELD_WIDTH / 2.0) * METER_TO_PIXEL);
		posServoresetY = IMAGE_HALF_WIDTH;
		montecarlo.servoreset(posServoresetX, posServoresetY, 0, posServoresetX + (FIELD_WIDTH * METER_TO_PIXEL), posServoresetY, 0, 20);
		//////

		RPROP = 0;
		flag = 1;
	}
	
	if (flag && data.hardware.servo_switch == 0) flag = 0;
#endif
	
	// 全探索 -Shift & Ctrl-
	if (muKeyPush(VK_SHIFT) && muKeyPush(VK_CONTROL)){
		spread = 1;
		spreadflag = 0;
		RPROP = 0;

		int cnt = 0;
		// コンパス角度の代入
		double compassangle = data.hardware.compass;
		// 分解能
		double angleres = (2 * M_PI) / LINE_NUM;
		double maxConf = 0, maxAngle = 0;
		int maxX = 0, maxY = 0;

		for (int i = 0; i < (int)IMAGE_HEIGHT; i++){
			for (int j = 35; j < (int)IMAGE_WIDTH - 35; j++){
				double k = compassangle - (M_PI / 2);

				while (k < compassangle + (M_PI / 2)){
					double fullsearchlike = calcLikelihood(i, j, muLimit2PI(k));
					if (maxConf < fullsearchlike){
						cnt++;
						maxX = i;
						maxY = j;
						maxAngle = muLimit2PI(k);
						maxConf = fullsearchlike;
					}
					k = k + angleres;
				}
			}
		}
		// 全探索結果をパーティクルに代入
		montecarlo.setParticles(maxX, maxY, maxAngle, maxConf);
	}
	
	// 拡散
	if (RPROP != 1 && spreadflag){
		montecarlo.spread(spread, data.hardware.compass);
		spread += 0.1;
		if (spread > 7){
			spreadflag = 0;
			spread = 1;
			montecarlo.reset(data.hardware.compass);
		}
	}
	
	// 現在位置をtmpに代入
	tmp.x = IMAGE_HALF_HEIGHT - (data.position.y * METER_TO_PIXEL);
	tmp.y = IMAGE_HALF_WIDTH - (data.position.x * METER_TO_PIXEL);
	tmp.angle = data.position.angle;
	
	// --------------------------------------------------------------------------
	// パーティクルフィルタ(PF)で位置推定
	// --------------------------------------------------------------------------
	// 各パーティクルの尤度(ゆうど)を計算する
	for (int i = 0; i < PARTICLE_NUM; i++) {
		// サンプル代入
		// 原点左上（画像座標系）
		double x, y, angle;
		montecarlo.sampleassign(i, x, y, angle);
		
		// 画面内
		if (i > 0 && x > 0 && x < IMAGE_WIDTH && y > 0 && y < IMAGE_HEIGHT) {
			
			// 白線が一定以上見える
			if (lineNum > 1) {
				// 尤度計算
				double like = calcLikelihood(x, y, angle);
				
				// 方位センサとの角度差が大きければ尤度を下げる
				if (fabs(muAngleDifference(angle, data.hardware.compass)) > M_PI / 2) like = 0;
				// 尤度を代入
				montecarlo.assignconf(i, like);
				
			}
		}
		// 画面外のパーティクルは消す
		else montecarlo.assignconf(i, 0.0);
	}
	
	// パーティクルフィルタによる推定
	confidence = montecarlo.estimate(tmpPF.x, tmpPF.y, tmpPF.angle);
	//data.position.conf_log = confidence; //ログ用
	
	// 尤度閾値
	const double threshold_A = 0.2; // 自己位置の閾値(値が小さいと甘くなる)
	threshold = pow(A_MAX*0.01 + A_RAND * (1 / 7.0), TOTAL_LINE_NUM - lineNum) * pow(threshold_A * A_HIT + A_RAND * (1 / 7.0), lineNum);
	//threshold = 0.0;
	
	

	if (confidence > threshold ){
		//printf("自己位置....OK \n");
		spreadflag = 0;
		spread -= 0.05;
		if (spread < 1){
			spread = 1;
		}
	}
	else{
		//printf("自己位置....NG \n");
		spreadflag = 1;
		// 尤度が低い場合はオドメトリ
		tmpPF.angle = tmp.angle + (data.odometry.omega * data.loopTime * 0.001);
		tmpPF.y = tmp.y - (data.odometry.velocity * cos(tmpPF.angle + data.odometry.angle) * data.loopTime * 0.001) * METER_TO_PIXEL;
		tmpPF.x = tmp.x - (data.odometry.velocity * sin(tmpPF.angle + data.odometry.angle) * data.loopTime * 0.001) * METER_TO_PIXEL;

	}
	

	// --------------------------------------------------------------------------
	// PerfectMatchで最適化
	// --------------------------------------------------------------------------
	if (RPROP == 1){
		//printf("RPROP処理中\n");
		static int PFreset = 0;
		static double sigma_odo_x = 1.0, sigma_odo_y = 1.0, sigma_odo_angle = 1.0;
		//const double sigma_vis_x = 5.3520, sigma_vis_y = 4.5829, sigma_vis_angle = 0.0094346;
		const double sigma_vis_x = 10.0, sigma_vis_y = 10.0, sigma_vis_angle = 0.0001;
		const double odo_alpha = 1.0;


		if (lastRPROP == 0){
			// 初期化
			Estimate_visual.x = Estimate_odometry.x = tmpPF.x;
			Estimate_visual.y = Estimate_odometry.y = tmpPF.y;
			Estimate_visual.angle = Estimate_odometry.angle = muLimit2PI(tmpPF.angle);
		}
		else{
			Estimate_visual.x = tmpPF.x;
			Estimate_visual.y = tmpPF.y;
			Estimate_visual.angle = muLimit2PI(tmpPF.angle);
			Estimate_odometry.x = tmp.x;
			Estimate_odometry.y = tmp.y;
			Estimate_odometry.angle = tmp.angle;
		}

		// オドメトリによる位置推定
		montecarlo.motionmodelRPROP(data.loopTime, Estimate_odometry.x, Estimate_odometry.y, Estimate_odometry.angle, data.odometry.velocity, data.odometry.omega, data.odometry.angle);

		//printf("x = %4.1lf , y = %4.1lf , θ = %4.1lf \n",tmp.x,tmp.y,tmp.angle);
		//printf("delatax = %lf \n", delta_x);

		// RPROP処理を10回適用
		for (int i = 0; i < 10; i++){
			E = AppErrFunc(Estimate_visual.x, Estimate_visual.y, Estimate_visual.angle);
			Ex = AppErrFunc(Estimate_visual.x + 1, Estimate_visual.y, Estimate_visual.angle);
			Ey = AppErrFunc(Estimate_visual.x, Estimate_visual.y + 1, Estimate_visual.angle);
			Et = AppErrFunc(Estimate_visual.x, Estimate_visual.y, Estimate_visual.angle + 0.09);

			lastDif_x = montecarlo.MinimizeErr(1, Estimate_visual.x, delta_x, Ex - E, lastDif_x);
			lastDif_y = montecarlo.MinimizeErr(2, Estimate_visual.y, delta_y, Ey - E, lastDif_y);
			lastDif_t = montecarlo.MinimizeErr(3, Estimate_visual.angle, delta_t, Et - E, lastDif_t);
		}
		double aveE = E / lineNum;	// 誤差の平均確認用(0.3を超えると誤差が大きい気がする)
		//printf("E average = %lf \n", aveE);

		// オドメトリ分散更新
		sigma_odo_x = sigma_odo_x + odo_alpha * pow2(Estimate_odometry.x - tmp.x);
		sigma_odo_y = sigma_odo_y + odo_alpha * pow2(Estimate_odometry.y - tmp.y);
		sigma_odo_angle = sigma_odo_angle + odo_alpha * pow2(Estimate_odometry.angle - tmp.angle);

		//printf("sigma x = %lf \n", sigma_odo_x);
		//printf("sigma angle = %lf \n", sigma_odo_angle);

		//printf("angle vis === %lf \n", Estimate_visual.angle);
		//printf("angle odo === %lf \n", Estimate_odometry.angle);

		if (fabs(Estimate_visual.angle) > (M_PI / 2) && fabs(Estimate_odometry.angle) > (M_PI / 2)){
			if (musign(Estimate_visual.angle) != musign(Estimate_odometry.angle)){
				if (musign(Estimate_visual.angle)){
					Estimate_visual.angle = (M_PI * 2) + Estimate_visual.angle;
				}
				else{
					Estimate_odometry.angle = (M_PI * 2) + Estimate_odometry.angle;
				}
			}
		}

		tmp.x = (sigma_vis_x * Estimate_odometry.x + sigma_odo_x * Estimate_visual.x) / (sigma_vis_x + sigma_odo_x);
		tmp.y = (sigma_vis_y * Estimate_odometry.y + sigma_odo_y * Estimate_visual.y) / (sigma_vis_y + sigma_odo_y);
		tmp.angle = (sigma_vis_angle * Estimate_odometry.angle + sigma_odo_angle * Estimate_visual.angle) / (sigma_vis_angle + sigma_odo_angle);
		//tmp.angle = Estimate_visual.angle;

		sigma_odo_x = (sigma_vis_x * sigma_odo_x) / (sigma_vis_x + sigma_odo_x);
		sigma_odo_y = (sigma_vis_y * sigma_odo_y) / (sigma_vis_y + sigma_odo_y);
		sigma_odo_angle = (sigma_vis_angle * sigma_odo_angle) / (sigma_vis_angle + sigma_odo_angle);


		if (fabs(muAngleDifference(tmp.angle, data.hardware.compass)) > M_PI / 2 || aveE > 0.4){
			PFreset++;
			if (PFreset > 10){
				PFreset = 0;
				RPROP = 0;
				montecarlo.reset(data.hardware.compass);
				//montecarlo.resetpoint((int)tmp.x, (int)tmp.y, tmp.angle, 5);
				//spread = 3;
				//spreadflag = 1;
				sigma_odo_x = 1.0;
				sigma_odo_y = 1.0;
				sigma_odo_angle = 1.0;
			}
		}
		else{
			PFreset -= 5;
			if (PFreset < 0)PFreset = 0;
		}
	}
	else{
		tmp.x = tmpPF.x;
		tmp.y = tmpPF.y;
		tmp.angle = tmpPF.angle;
	}

	// 自己位置
	position.x = (IMAGE_HALF_HEIGHT - tmp.y) * PIXEL_TO_METER;
	position.y = (IMAGE_HALF_WIDTH - tmp.x) * PIXEL_TO_METER;
	position.angle = muLimit2PI(tmp.angle);

	lastRPROP = RPROP;

	// 自己位置の偏差の計算
	double DisDeviation = sqrt(pow(position.x - data.position.x, 2) + pow(position.y - data.position.y, 2));

	// RPROP適用
	

//	if (RPROP == 1 && DisDeviation <= 0.5){
	if (RPROP == 1) {
		// 最適化処理の値を代入
		data.position.x = position.x;
		data.position.y = position.y;
		data.position.angle = position.angle;
		data.position.confidence = 1.0;
	}
	// PF適用
	else {
		if (DisDeviation <= 0.5)
		{
		
		// パーティクルフィルタの値を代入
		data.position.x = position.x;
		data.position.y = position.y;
		data.position.angle = position.angle;
		}
		else 
		{
		}
		// 尤度が高ければ代入
		if (confidence > threshold) {
			data.position.confidence = confidence;
			RPROP = 1;		//パーフェクトマッチやめたいときはこれを0にしてね
		}
		// 尤度が低かったらオドメトリ
		else {
			data.position.confidence = 0.0;
			RPROP = 0;
		}
	}

	if (flag == 1)
	{
		data.position.x = position.x;
		data.position.y = position.y;
		data.position.angle = position.angle;
	}
	else
	{

	}

	// 処理時間計測
	clock_end = muGetTickCount();
	data.localizationTime = (clock_end - clock_start);
	//printf("自己位置処理時間 === %f\n", (double)(clock_end - clock_start));

	data.PMflag = RPROP;

	// 自己位置を表示
	if (data.debug) {
		// 描画座標
		CvPoint pos, dir;
		// 白線表示
		for (int i = 0; i < TOTAL_LINE_NUM; i++) {
			if (lines[i].distance > 0.0) {
				pos = cvPoint(
					(int)(images.center.x - position.y * METER_TO_PIXEL - sin(lines[i].angle + position.angle) * (lines[i].distance * METER_TO_PIXEL)),
					(int)(images.center.y - position.x * METER_TO_PIXEL - cos(lines[i].angle + position.angle) * (lines[i].distance * METER_TO_PIXEL)));
				
				cvCircle(images.position, pos, 1, CV_RGB(255, 255, 128));
			}
		}
		// 障害物表示
		for (int i = 0; i < MAX_OBSTACLE_NUM; i++) {
			if (data.obstacles[i].distance > 0.0) {
				
				CvScalar color = (data.obstacles[i].fromTM) ? CV_RGB(128, 128, 128) : CV_RGB(64, 64, 64);
				
				pos = cvPoint(
					(int)(images.center.x - data.obstacles[i].position.y * METER_TO_PIXEL),
					(int)(images.center.y - data.obstacles[i].position.x * METER_TO_PIXEL));
				
				dir = cvPoint(
					(int)(pos.x - sin(data.obstacles[i].speed.theta) * data.obstacles[i].speed.norm * METER_TO_PIXEL),
					(int)(pos.y - cos(data.obstacles[i].speed.theta) * data.obstacles[i].speed.norm * METER_TO_PIXEL));

				cvCircle(images.position, pos, 7, color, CV_FILLED);
				cvLine(images.position, pos, dir, color);
			}
		}
		// 味方ロボット表示
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].available) {
				pos = cvPoint(
					(int)(images.center.x - data.teammates[i].position.y * METER_TO_PIXEL),
					(int)(images.center.y - data.teammates[i].position.x * METER_TO_PIXEL));

				dir = cvPoint(
					(int)(pos.x - sin(data.teammates[i].position.angle) * 10),
					(int)(pos.y - cos(data.teammates[i].position.angle) * 10));

				cvCircle(images.position, pos, 5, CV_RGB(128, 128, 128), 3);
				cvLine(images.position, pos, dir, CV_RGB(128, 128, 128), 3);
			}
		}

		// パーティクル表示
		//if (RPROP != 1)
		montecarlo.show(images.position);

		// 自己位置表示
		pos = cvPoint(
			(int)(images.center.x - data.position.y * METER_TO_PIXEL), 
			(int)(images.center.y - data.position.x * METER_TO_PIXEL));
		
		dir = cvPoint(
			(int)(pos.x - sin(data.position.angle) * 10.0),
			(int)(pos.y - cos(data.position.angle) * 10.0));
		
		if (RPROP == 1){
			cvCircle(images.position, pos, 5, CV_RGB(0, 0, 255), 3);
			cvLine(images.position, pos, dir, CV_RGB(0, 0, 255), 3);
		}
		else{
			cvCircle(images.position, pos, 5, CV_RGB(255, 0, 0), 3);
			cvLine(images.position, pos, dir, CV_RGB(255, 0, 0), 3);
		}

		// ボール位置表示
		if (data.ball.distance > 0.0) {
			pos = cvPoint(
				(int)(IMAGE_HALF_WIDTH - data.ball.position.y * METER_TO_PIXEL),
				(int)(IMAGE_HALF_HEIGHT - data.ball.position.x * METER_TO_PIXEL));

			dir = cvPoint(
				(int)(pos.x - sin(data.ball.speed.theta) * data.ball.speed.norm * METER_TO_PIXEL),
				(int)(pos.y - cos(data.ball.speed.theta) * data.ball.speed.norm * METER_TO_PIXEL));

			cvCircle(images.position, pos, 3, CV_RGB(255, 128, 0), CV_FILLED);
			cvLine(images.position, pos, dir, CV_RGB(255, 128, 0));
		}
	}
}

// --------------------------------------------------------------------------
// Vision::calcLikelihood(画像, X座標[pixel], Y座標[pixel], 角度[rad])
// 状態(x,y,angle)のパーティクルの尤度(ゆうど)を計算する
// 戻り値 尤度
// --------------------------------------------------------------------------
double Vision::calcLikelihood(double x, double y, double angle)
{
	// 検出最大長さの設定
	double LINE_LENGTH = 6.0;

	int num = 0;
	double product_likelihood = 1.0;

	// 全レイヤーを走査
	for (int i = 0; i < LAYER_NUM; i++) {

		double p_max = 1.0;	// 非検出
		double p_hit = 0.0;	// 検出

		static double p_rand = 1 / 7.0;

		// スキャンライン数
		int lineNum = LINE_NUM;

		// 角度の変化
		double theta_k = (2.0 * M_PI) / lineNum;

		// 何本目のスキャンラインから始めるか計算
		int lineAngle = (int)(muLimit2Positive(angle) / theta_k);

		// スキャンラインを走査
		for (int j = 0; j < lineNum; j++) {
			// 初期化
			p_max = 0.01;
			p_hit = 0.0;

			// i層j番目のスキャンライン
			int k = LINE_NUM * i + j;

			// 白線がある＆最大長さより短い
			if (lines[k].distance > 0.0 && lines[k].distance < LINE_LENGTH) {
				// 非検出を0に
				p_max = 0.0;

				// モデルの白線データを取得
				int j2 = (j + lineAngle < lineNum) ? (j + lineAngle) : (j + lineAngle - lineNum);
				int k2 = LINE_NUM * i + j2;

				// 計測端点をワールド座標に投影
				int pos_end_x = (int)((x - (lines[k].distance * METER_TO_PIXEL) * sin(theta_k * k2)));
				int pos_end_y = (int)((y - (lines[k].distance * METER_TO_PIXEL) * cos(theta_k * k2)));

				if (pos_end_x < 0 || pos_end_x >= IMAGE_HEIGHT || pos_end_y < 0 || pos_end_y >= IMAGE_WIDTH){
					p_hit = 0.0;
				}
				else{
					p_hit = CV_IMAGE_ELEM(images.Likelihoodmap, uchar, pos_end_y, pos_end_x) / 255.0;
				}
				num++;
			}

			double probability = A_MAX * p_max + A_HIT * p_hit + A_RAND * p_rand;
			product_likelihood = product_likelihood * probability;
		}
	}

	// 白線が見つからない
	if (!num) return 0.0;

	return product_likelihood;
}

// --------------------------------------------------------------------------
// Vision::AppErrFunc(X座標[pixel], Y座標[pixel], 角度[rad])
// 状態(x,y,θ)に誤差関数を適用する
// 戻り値 誤差関数の適用結果
// --------------------------------------------------------------------------
double Vision::AppErrFunc(double x, double y, double angle)
{
	// 検出最大長さの設定
	double LINE_LENGTH = 6.0;

	int num = 0;
	double E = 0.0;

	// 全レイヤーを走査
	for (int i = 0; i < LAYER_NUM; i++) {

		// スキャンライン数
		int lineNum = LINE_NUM;

		// 角度の変化
		double theta_k = (2.0 * M_PI) / lineNum;

		// 何本目のスキャンラインから始めるか計算
		int lineAngle = (int)(muLimit2Positive(angle) / theta_k);

		// スキャンラインを走査
		for (int j = 0; j < lineNum; j++) {

			// i層j番目のスキャンライン
			int k = LINE_NUM * i + j;

			// 白線がある＆最大長さより短い
			if (lines[k].distance > 0.0 && lines[k].distance < LINE_LENGTH) {

				// モデルの白線データを取得
				int j2 = (j + lineAngle < lineNum) ? (j + lineAngle) : (j + lineAngle - lineNum);
				int k2 = LINE_NUM * i + j2;

				// 計測端点をワールド座標に投影
				int pos_end_x = (int)((x - (lines[k].distance * METER_TO_PIXEL) * sin(theta_k * k2)));
				int pos_end_y = (int)((y - (lines[k].distance * METER_TO_PIXEL) * cos(theta_k * k2)));

				// マップの範囲外に検出点がある
				if (pos_end_x < 0 || pos_end_x >= IMAGE_HEIGHT || pos_end_y < 0 || pos_end_y >= IMAGE_WIDTH){
					E = E + 1;
				}
				// マップの範囲内に検出点がある
				else{
					// 誤差マップを適用
					E = E + (double)(CV_IMAGE_ELEM(images.Errmap, uchar, pos_end_y, pos_end_x)) / 255.0;
				}
				// 白線区間検出用
				//if (onlines[k].distance > 0.0 && onlines[k].distance < LINE_LENGTH){
				//	for (double l = 0.1; l < (onlines[k].distance - lines[k].distance); l = l + 0.1){
				//		// 計測端点をワールド座標に投影
				//		int pos_end_x = (int)((x - ((lines[k].distance + l) * METER_TO_PIXEL) * sin(theta_k * k2)));
				//		int pos_end_y = (int)((y - ((lines[k].distance + l) * METER_TO_PIXEL) * cos(theta_k * k2)));
				//		// マップの範囲外に検出点がある
				//		if (pos_end_x < 0 || pos_end_x >= IMAGE_HEIGHT || pos_end_y < 0 || pos_end_y >= IMAGE_WIDTH){
				//			E = E + 1;
				//		}
				//		// マップの範囲内に検出点がある
				//		else{
				//			// 誤差マップを適用
				//			E = E + (double)(CV_IMAGE_ELEM(images.Errmap, uchar, pos_end_y, pos_end_x)) / 255.0;
				//		}
				//	}
				//}
				num++;
			}
		}
	}

	// 白線が見つからない
	if (!num) return 0.0;

	return E;
}



int Vision::musign(double x)
{
	if (signbit(x)){
		return 1;
	}
	else{
		return 0;
	}
}
