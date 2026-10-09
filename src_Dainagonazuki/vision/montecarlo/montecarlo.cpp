#include "./montecarlo.h"
#include "../images/images.h"
#include "../mt/MT.h"
#include "../vision.h"

// --------------------------------------------------------------------------
// MonteCarlo::MonteCarlo()
// コンストラクタです。MonteCarloクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
MonteCarlo::MonteCarlo()
{
	// シードを現在時刻
	init_genrand((unsigned)time(NULL));

	// パーティクルの初期化
	randomreset();
}

// --------------------------------------------------------------------------
// MonteCarlo::~MonteCarlo()
// デストラクタです。MonteCarloクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
MonteCarlo::~MonteCarlo()
{
}

// --------------------------------------------------------------------------
// MonteCarlo::estimate(X座標, Y座標, 角度θ)
// パーティクルを更新し推定値を求める
// 戻り値 尤度
// --------------------------------------------------------------------------
double MonteCarlo::estimate(double &x, double &y, double &angle)
{
	double sumX = 0, sumY = 0, sumR = 0, sumConf = 0, maxConf = 0;
	double infpro = 0.0;

	// 重み付き平均
	for (int i = 0; i < PARTICLE_NUM; i++) {
		sumX += particles[i].confidence * particles[i].x;
		sumY += particles[i].confidence * particles[i].y;
		sumR += particles[i].confidence * particles[i].angle;
		sumConf += particles[i].confidence;
		if (maxConf < particles[i].confidence) maxConf = particles[i].confidence;
	}

	// 推定値を代入
	x = sumX / sumConf;
	y = sumY / sumConf;
	angle = sumR / sumConf;


	// 尤度の正規化
	for (int i = 0; i < PARTICLE_NUM; i++){
		if (maxConf > 0.0){
			particles[i].confidence = particles[i].confidence / sumConf;
			infpro = infpro + (particles[i].confidence * particles[i].confidence);
		}
		else{
			particles[i].confidence = 1.0 / PARTICLE_NUM;
		}
		//data.position.conf_log = particles[i].confidence;
	}

	double pwerr = 1.0 / infpro;
	//printf("尤度の相乗 = %lf \n", pwerr);

	// 次のモデルの状態を推定する
	//if(pwerr < 10)
	
	lowVarianceSampler();

	return maxConf;
}

// --------------------------------------------------------------------------
// MonteCarlo::motionmodelPF(1ループ時間，速度，角速度，角度)
// 動作モデルを適用して全パーティクルを移動
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::motionmodelPF(double looptime, double velocity, double omega, double angle)
{
	//velocity = omega = angle = 0;

	// ノイズも付与したいなぁ
	for (int i = 0; i < PARTICLE_NUM; i++){
		particles[i].angle += (omega * looptime * 0.001) + RandRange(0.1);
		//particles[i].angle = muLimit2PI(particles[i].angle);
		particles[i].y += -(velocity * cos(particles[i].angle + angle) * looptime * 0.001) * METER_TO_PIXEL + RandRange(1.0);
		particles[i].x += -(velocity * sin(particles[i].angle + angle) * looptime * 0.001) * METER_TO_PIXEL + RandRange(1.0);   // ←画像座標系に合わせる
	}
}

// --------------------------------------------------------------------------
// MonteCarlo::motionmodelodometry(1ループ時間，速度，角速度，角度)
// オドメトリ情報に基づいてサンプリング(確立ロボティクス参照)
// 戻り値 なし
// ※使ってない
// --------------------------------------------------------------------------
void MonteCarlo::motionmodelodometry(double looptime, double odovelocity, double odoomega, double odoangle, double posx, double posy, double posangle)
{
	// 画像座標系での計算
	double alfa1 = 0.1, alfa2 = 1, alfa3 = 0.1, alfa4 = 0.1;

	for (int i = 0; i < PARTICLE_NUM; i++){

		double dx = odovelocity * cos(particles[i].angle + odoangle) * looptime * 0.001;
		double dy = odovelocity * sin(particles[i].angle + odoangle) * looptime * 0.001;
		double dtheta = odoomega * looptime * 0.001;

		double drot1 = muLimit2PI(atan2(dy, dx) - particles[i].angle);
		double dtrans = sqrt((dx*dx) + (dy*dy));
		double drot2 = muLimit2PI(dtheta - drot1);

		double hatdrot1 = drot1 - normaldistribution(alfa1 * (drot1 * drot1) + alfa2 * (dtrans * dtrans))*0.1;
		double hatdtrans = dtrans - normaldistribution(alfa3 * (dtrans*dtrans) + alfa4 * (drot1*drot1) + alfa4 * (drot2*drot2));
		double hatdrot2 = drot2 - normaldistribution(alfa1 * (drot2 * drot2) + alfa2 * (dtrans * dtrans))*0.1;

		// 確認用
		//if (i == 0){
		//	printf("hatdro1+hatdrot2 = %lf \n", hatdrot1 + hatdrot2);
		//	printf("dx  = %10lf , dy = %10lf , dthe = %10lf \n", dx, dy, dtheta);
		//	printf("dr1    = %10lf \n", drot1);
		//	printf("dr2    = %10lf \n", drot2);
		//	printf("hatdr1 = %10lf \n", hatdrot1);
		//	printf("hatdr2 = %10lf \n", hatdrot2);
		//}

		// 現在の自己位置基準
		double xd = posx + hatdtrans * cos(posangle + hatdrot1);
		double yd = posy + hatdtrans * sin(posangle + hatdrot1);

		if (abs(particles[i].angle) > M_PI*0.9){
			hatdrot1 = drot1;
			hatdrot2 = drot2;
		}

		double hadsum = hatdrot1 + hatdrot2;

		if (fabs(hadsum) > M_PI / 3.0){
			hadsum = copysign(M_PI / 3.0, hadsum);
		}

		particles[i].x = IMAGE_HALF_WIDTH - yd * METER_TO_PIXEL;
		particles[i].y = IMAGE_HALF_HEIGHT - xd * METER_TO_PIXEL;
		particles[i].angle = muLimit2PI(posangle + hadsum);

		// パーティクル基準
		//double xd = particles[i].y - hatdtrans * cos(particles[i].angle + hatdrot1) * METER_TO_PIXEL;
		//double yd = particles[i].x - hatdtrans * sin(particles[i].angle + hatdrot1) * METER_TO_PIXEL;

		//if (abs(particles[i].angle) > M_PI*0.9){
		//	hatdrot1 = drot1;
		//	hatdrot2 = drot2;
		//}

		//particles[i].x = yd;
		//particles[i].y = xd;
		//particles[i].angle = muLimit2PI( particles[i].angle + hatdrot1 + hatdrot2 );
	}
}

// --------------------------------------------------------------------------
// MonteCarlo::motionmodelRPROP(1ループ時間，x座標, y座標, 角度, 速度，角速度，角度)
// 動作モデルを適用して位置を移動
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::motionmodelRPROP(double looptime, double &x, double &y, double &theta, double velocity, double omega, double angle)
{
	theta += (omega * looptime * 0.001) + RandRange(0.01);
	y += -(velocity * cos(theta + angle) * looptime * 0.001) * METER_TO_PIXEL + RandRange(0.1);
	x += -(velocity * sin(theta + angle) * looptime * 0.001) * METER_TO_PIXEL + RandRange(0.1);   // ←画像座標系に合わせる
}

// --------------------------------------------------------------------------
// MonteCarlo::normaldistribution(標準偏差)
// 平均0,標準偏差sigmaの近似された正規分布
// 戻り値 
// --------------------------------------------------------------------------
double MonteCarlo::normaldistribution(double sigma)
{
	double sample = 0;
	for (int i = 0; i < 12; i++){
		sample += (genrand_real1() * 2 * sigma) - sigma;
	}

	return (sample / 12);
}

// --------------------------------------------------------------------------
// MonteCarlo::sampleassign(番号，X座標, Y座標, 角度θ)
// パーティクルの値を与える
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::sampleassign(int i, double &x, double &y, double &angle)
{
	// x,y,angleにパーティクルの値を渡す
	x = particles[i].x;
	y = particles[i].y;
	angle = particles[i].angle;
}

// --------------------------------------------------------------------------
// MonteCarlo::assignconf(番号，計算した尤度)
// 尤度をパーティクルに代入する
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::assignconf(int i, double like)
{
	particles[i].confidence = like;
}

// --------------------------------------------------------------------------
// MonteCarlo::lowVarianceSampler(引数なし)
// パーティクルのリサンプリング
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::lowVarianceSampler()
{
	Particles selectedparticle[PARTICLE_NUM];

	// 初期化
	selectedparticle[0].x = particles[0].x;
	selectedparticle[0].y = particles[0].y;
	selectedparticle[0].angle = particles[0].angle;

	double r = genrand_real1() / PARTICLE_NUM;
	double c = particles[0].confidence;
	int  i = 0;

	for (int j = 0; j < PARTICLE_NUM; j++){
		double U = r + ((double)j / PARTICLE_NUM);

		while (U>c){
			i++;
			c = c + particles[i].confidence;
			//selectedparticle.x = particles[i].x;// +0.1 * ((genrand_real1() * 2) - 1);
			//selectedparticle.y = particles[i].y;// +0.1 * ((genrand_real1() * 2) - 1);
			//selectedparticle.angle = particles[i].angle;// +0.1 * ((genrand_real1() * 2) - 1);
		}

		// 以下ダメなやつ
		selectedparticle[j].x = particles[i].x;// +0.1 * ((genrand_real1() * 2) - 1);
		selectedparticle[j].y = particles[i].y;// +0.1 * ((genrand_real1() * 2) - 1);
		selectedparticle[j].angle = particles[i].angle;// +0.1 * ((genrand_real1() * 2) - 1);

		/*古代のバージョン
		particles[j].x = selectedparticle.x + 0.1 * ((genrand_real1() * 2) - 1);
		particles[j].y = selectedparticle.y + 0.1 * ((genrand_real1() * 2) - 1);
		particles[j].angle = selectedparticle.angle + 0.1 * ((genrand_real1() * 2) - 1);
		*/
		//if (fabs(particles[i].angle) > 3.0)selectedparticle[j].angle = particles[i].angle;
		//else selectedparticle[j].angle = particles[i].angle + 0.1 * ((genrand_real1() * 2) - 1);

		//if (selectedparticle[j].x < 0){
		//	selectedparticle[j].x = 0.0;
		//}
		//else if (selectedparticle[j].x > IMAGE_WIDTH){
		//	selectedparticle[j].x = IMAGE_WIDTH - 1;
		//}
		//if (selectedparticle[j].y < 0){
		//	selectedparticle[j].y = 0.0;
		//}
		//else if (selectedparticle[j].y > IMAGE_HEIGHT){
		//	selectedparticle[j].y = IMAGE_HEIGHT - 1;
		//}
	}

	for (int i = 0; i < PARTICLE_NUM; i++){
		particles[i].x = selectedparticle[i].x;
		particles[i].y = selectedparticle[i].y;
		particles[i].angle = selectedparticle[i].angle;
		particles[i].confidence = 0;
	}

}

// --------------------------------------------------------------------------
// MonteCarlo::show(画像)
// パーティクルの表示
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::show(IplImage *image)
{
	// パーティクル表示
	for (int i = 0; i < PARTICLE_NUM; i++) {
		CvPoint pos = cvPoint((int)particles[i].x, (int)particles[i].y);
		CvPoint dir = cvPoint((int)(pos.x - 5.0 * sin(particles[i].angle)), (int)(pos.y - 5.0 * cos(particles[i].angle)));
		cvCircle(image, pos, 3, CV_RGB(0, 128, particles[i].confidence * 255));
		cvLine(image, pos, dir, CV_RGB(0, 128, particles[i].confidence * 255));
	}
}

// --------------------------------------------------------------------------
// MonteCarlo::spread(拡散係数)
// パーティクルの拡散
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::spread(double k, double compass)
{
	const double th = M_PI / 4;
	for (int i = 0; i < PARTICLE_NUM; i++){
		particles[i].x = particles[i].x + (genrand_real1() * 2 * k * 2) - k * 2;
		particles[i].y = particles[i].y + (genrand_real1() * 2 * k * 2) - k * 2;

		if (fabs(particles[i].angle) < 3.0)particles[i].angle = muLimit2PI(particles[i].angle + 0.1 * ((genrand_real1() * 2 * k) - k));
		if (fabs(particles[i].angle) >(fabs(compass) + th)){
			particles[i].angle = muLimit2PI(compass + 0.1 * ((genrand_real1() * 2 * k) - k));
		}
		particles[i].confidence = 0;
	}
}

// --------------------------------------------------------------------------
// MonteCarlo::reset(コンパス角度)
// コンパス角度を考慮したパーティクルのリセット
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::reset(double compass)
{
	for (int i = 0; i < PARTICLE_NUM; i++){
		// x座標
		particles[i].x = genrand_int32() % ((int)IMAGE_HEIGHT - 1);
		// y座標
		particles[i].y = genrand_int32() % ((int)IMAGE_WIDTH - 1);
		// 角度
		particles[i].angle = compass + (genrand_real1() * 2 * M_PI / 6) - M_PI / 6;
		// 尤度
		particles[i].confidence = 0.0;
	}
}

// --------------------------------------------------------------------------
// MonteCarlo::noise(ノイズ加えるパーティクルの個数,コンパス角度)
// 自己位置OKの閾値を超えている場合でも、指定の個数だけランダムにパーティクルをリセット
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::noise(int num, double compass)
{
	// num個だけランダムにリセット
	for (int i = 0; i < num; i++){
		// ランダムにパーティクルを選択
		int randnum = muRandRange(0, PARTICLE_NUM - 1);

		// x座標
		particles[randnum].x = genrand_int32() % ((int)IMAGE_HEIGHT - 1);
		// y座標
		particles[randnum].y = genrand_int32() % ((int)IMAGE_WIDTH - 1);
		// 角度
		particles[randnum].angle = compass + (genrand_real1() * 2 * M_PI / 3) - M_PI / 3;
		// 尤度
		particles[randnum].confidence = 0.0;
	}
}

// --------------------------------------------------------------------------
// MonteCarlo::randomreset(引数なし)
// ランダムなパーティクルのリセット
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::randomreset()
{
	for (int i = 0; i < PARTICLE_NUM; i++){
		// x座標
		particles[i].x = genrand_int32() % ((int)IMAGE_HEIGHT - 1);
		// y座標
		particles[i].y = genrand_int32() % ((int)IMAGE_WIDTH - 1);
		// 角度
		particles[i].angle = (genrand_real1() * 2 * M_PI) - M_PI;
		// 尤度
		particles[i].confidence = 0.0;
	}
}

// --------------------------------------------------------------------------
// MonteCarlo::servoreset(X座標1, Y座標1, 角度θ1，X座標2, Y座標2, 角度θ2，拡散幅)
// リスタートポイント付近でのパーティクルのリセット
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::servoreset(int x1, int y1, double r1, int x2, int y2, double r2, int width)
{
	for (int i = 0; i < (int)(PARTICLE_NUM / 2); i++){
		// x座標
		particles[i].x = genrand_int32() % (2 * width + 1) + (x1 - width);
		// y座標
		particles[i].y = genrand_int32() % (2 * width + 1) + (y1 - width);
		// 角度
		particles[i].angle = r1 + ((genrand_real1() * 2 * 0.2) - 0.2);
		// 尤度
		particles[i].confidence = 0.0;
	}
	for (int i = (int)(PARTICLE_NUM / 2); i < PARTICLE_NUM; i++){
		// x座標
		particles[i].x = genrand_int32() % (2 * width + 1) + (x2 - width);
		// y座標
		particles[i].y = genrand_int32() % (2 * width + 1) + (y2 - width);
		// 角度
		particles[i].angle = r2 + ((genrand_real1() * 2 * 0.2) - 0.2);
		// 尤度
		particles[i].confidence = 0.0;
	}
}

// --------------------------------------------------------------------------
// MonteCarlo::servoreset(X座標1, Y座標1, 角度θ1，X座標2, Y座標2, 角度θ2，拡散幅)
// リスタートポイント付近でのパーティクルのリセット
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::resetpoint(int x, int y, double r, int width)
{
	for (int i = 0; i < PARTICLE_NUM; i++){
		// x座標
		particles[i].x = genrand_int32() % (2 * width + 1) + (x - width);
		// y座標
		particles[i].y = genrand_int32() % (2 * width + 1) + (y - width);
		// 角度
		particles[i].angle = r + ((genrand_real1() * 2 * 0.2) - 0.2);
		// 尤度
		particles[i].confidence = 0.0;
	}
}

// --------------------------------------------------------------------------
// MonteCarlo::setParticles(X座標, Y座標, 角度θ)
// 全探索結果からパーティクルをその地点にサンプリング
// 戻り値 なし
// --------------------------------------------------------------------------
void MonteCarlo::setParticles(int x, int y, double angle, double conf){
	for (int i = 0; i < PARTICLE_NUM; i++){
		// x座標
		particles[i].x = x;
		// y座標
		particles[i].y = y;
		// 角度
		particles[i].angle = angle;
		// 尤度
		particles[i].confidence = conf;
	}
}

// --------------------------------------------------------------------------
// MonteCarlo::MinimizeErr(軸番号, 座標値, 増減値, 差分, 過去の差分)
// パーティクルを更新し推定値を求める
// 戻り値 尤度
// --------------------------------------------------------------------------
double MonteCarlo::MinimizeErr(int num, double &elem, double &delta, double Dif, double lastDif)
{
	const double etaPlus = 1.2;
	const double etaMinus = 0.5;
	double deltaMax = 5.0;
	double deltaMin = 0.00001;

	double LastDif = 0.0;
	double shift = 0.0;
	int sign = (Dif > 0) - (Dif < 0);

	if (num == 3){
		deltaMax = 1.0;
		deltaMin = 0.000001;
	}

	if (lastDif*Dif > 0){
		delta = min(delta*etaPlus, deltaMax);
		shift = -sign * delta;
		elem = elem + shift;
		LastDif = Dif;
	}
	else if (lastDif*Dif < 0){
		delta = max(delta*etaMinus, deltaMin);
		LastDif = 0.0;
	}
	else if (lastDif*Dif == 0){
		shift = -sign * delta;
		elem = elem + shift;
		LastDif = Dif;
	}

	return LastDif;

}

// --------------------------------------------------------------------------
// MonteCarlo::RandRange(範囲)
// 指定された範囲の乱数を生成します
// 戻り値 -範囲 ～ +範囲までの乱数
// --------------------------------------------------------------------------
double MonteCarlo::RandRange(double range)
{
	return range * ((genrand_real1() * 2) - 1);
}