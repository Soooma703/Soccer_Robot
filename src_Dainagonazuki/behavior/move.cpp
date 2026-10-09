#include "./behavior.h"

// --------------------------------------------------------------------------
// Behavior::move(速度, 方向, 角速度)
// 速度(m/s)、進行方向(rad)、角速度(rad/sec)で移動
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::move(double velocity, double angle, double omega)
{
	// 遠心力リミッタ

	//L1 = 0.2;ロボットの重心の高さ
	//L2 = 0.2;ロボットの半径
	//g  = 10.0;重力加速度
	//より、ロボット転倒の恐れがある力[N]は、
	//LIMITED_CENTRY_FUGEL_FORCE > (L2*ROBOT_WEIGHT*g)/L1

	const double	LIMITED_CENTRY_FUGEL_FORCE = 700.0 / 6;//350.0;// 45.0;　//6は安全率
	const double	ROBOT_WEIGHT = 35.0;

	double	threshold_velocity;

	double denominator = ROBOT_WEIGHT * fabs(omega);
	//printf("den:%lf\n", denominator);
	if (denominator >= 0.001) {
		threshold_velocity = LIMITED_CENTRY_FUGEL_FORCE / denominator;

		if (threshold_velocity < velocity) {
			// 限界速度を超えてる
			//printf("遠心力 is Limited!\n");
			velocity = threshold_velocity;
		}
	}

	// 速度制限
	if (velocity < 0.0) velocity = 0.0;
	//else if(velocity > 0.0) velocity = 1.0;	//←定速で走らせる時用
	else if (velocity > MAX_VELOCITY) velocity = MAX_VELOCITY;
	else {}


	// 角速度制限
	if (omega >  MAX_OMEGA) omega = MAX_OMEGA;
	else if (omega < -MAX_OMEGA) omega = -MAX_OMEGA;
	else {}

	// ベクトル計算
	double vx = velocity * cos(angle);
	double vy = velocity * sin(angle);
	double vr = omega;

	// 指令値
	hardware.motors.command.vx = vx;
	hardware.motors.command.vy = vy;
	hardware.motors.command.vr = vr;
}

// --------------------------------------------------------------------------
// Behavior::stop(引数なし)
// 停止
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::stop(void)
{
	move(0.0, 0.0, 0.0);
}

// --------------------------------------------------------------------------
// Behavior::moveto(データ, X座標, Y座標、角度R, 回避フラグ)
// XYで目標地点を指定
// 戻り値 1:着いたよ 0:まだだよ
// --------------------------------------------------------------------------
int Behavior::moveto(Data &data, double x, double y, double r, int flag)
{
	// マルチスレッド無効時
	if (data.SRloopTime == -1.0){
		data.SRloopTime = data.loopTime;
	}

	double target_x = x;
	double target_y = y;

	double obstacle_size = 2.0;// 1.0; //障害物サイズ
	double my_size = 1.0;//1.0;       //自分のサイズ
	double makespace = (obstacle_size + my_size) / 2.0;// 障害物と自分のサイズ


	//目標値と自己位置との距離
	double dist_tgt2me = muDistance(target_x, target_y, data.position.x, data.position.y);
	//障害物を避けるための閾値[rad]
	double th_obstacles_angle = 0.0;
	//障害物とターゲットのなす角度
	//data.obstacles[0].angle

	//自分から見た障害物の角度
	double angle_obs2me = muAngle(data.position.x, data.position.y, data.obstacles[0].position.x, data.obstacles[0].position.y);
	double angle_tgt2me = muAngle(data.position.x, data.position.y, target_x, target_y);
	double angle_bw_tgt2obs = angle_tgt2me - angle_obs2me;
	double obs2me_x, obs2me_y; //obs2me_x, yはロボット座標系
	//double obs_x, obs_y;  //obs_x, yは絶対座標系

	if (data.obstacles[0].distance > 0.0)
	{
		th_obstacles_angle = atan2(makespace, data.obstacles[0].distance);
		obs2me_x = data.obstacles[0].distance *  cos(angle_obs2me);
		obs2me_y = data.obstacles[0].distance *  sin(angle_obs2me);
		//obs_x = 1.0;
		//obs_y = 0.0;
	}
	else
	{
		//障害物がないときは、引数をそのまま目標値として使用する
		target_x = x;
		target_y = y;
	}

	double angle_avoidance = atan2(makespace, data.obstacles[0].distance);
	double sign = 1.0;

	if (angle_bw_tgt2obs < 0.0)
		sign = -1.0;
	else
		sign = 1.0;

	//最近傍の障害物に対して
	for (int j = 0; j < 1; j++) {
		//ターゲットが障害物より遠い場合
		if (data.obstacles[0].distance < dist_tgt2me){
			if (fabs(angle_bw_tgt2obs) < th_obstacles_angle){
				target_x = data.position.x + cos(sign*angle_avoidance)*obs2me_x - sin(sign*angle_avoidance)*obs2me_y;
				target_y = data.position.y + sin(sign*angle_avoidance)*obs2me_x + cos(sign*angle_avoidance)*obs2me_y;
				//x = cos(atan2(data.ball.distance, makespace))*target_x - sin(atan2(data.ball.distance, makespace))*target_y;
				//y = sin(atan2(data.ball.distance, makespace))*target_x + cos(atan2(data.ball.distance, makespace))*target_y;
			}
			else
			{
				//障害物よりターゲットが近いときはターゲットを目標値とする。
				target_x = x;
				target_y = y;
			}
		}
		else
		{
		}
	}

	data.moveto_position.x = target_x;
	data.moveto_position.y = target_y;
	data.moveto_position.angle = angle_avoidance;

	// 目標点を修正
	int error = 0;

	// ボールと障害物を結んだ直線を避ける
	if (flag & MOVE_AVOID_BALL2OBS) {
	}

	// 障害物を避ける
	if (flag & MOVE_AVOID_OBSTACLE_1M) {
		for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
			if (data.obstacles[j].distance > 0.0) {
				// 目標位置と障害物との距離
				double distance = muDistance(data.obstacles[j].position.x, data.obstacles[j].position.y, target_x, target_y);

				// 避ける
				if (distance < 1.0) {
					double angle = muAngle(data.obstacles[j].position.x, data.obstacles[j].position.y, target_x, target_y);
					target_x += 0.01 * cos(angle);
					target_y += 0.01 * sin(angle);
					error++;
				}
			}
		}
	}

	// ボール用
	if (data.ball.distance > 0.0) {
		// 目標位置とボールとの距離
		double distance = muDistance(data.ball.position.x, data.ball.position.y, target_x, target_y);

		// 1m避ける
		if (flag & MOVE_AVOID_BALL_1M) {
			if (distance < 1.0) {
				double angle = muAngle(data.ball.position.x, data.ball.position.y, target_x, target_y);
				target_x += 0.01 * cos(angle);
				target_y += 0.01 * sin(angle);
				error++;
			}
		}

		// 2m避ける
		if (flag & MOVE_AVOID_BALL_2M) {
			if (distance < 2.0) {
				double angle = muAngle(data.ball.position.x, data.ball.position.y, target_x, target_y);
				target_x += 0.01 * cos(angle);
				target_y += 0.01 * sin(angle);
				error++;
			}
		}

		// 3m避ける
		if (flag & MOVE_AVOID_BALL_3M) {
			if (distance < 3.0) {
				double angle = muAngle(data.ball.position.x, data.ball.position.y, target_x, target_y);
				target_x += 0.01 * cos(angle);
				target_y += 0.01 * sin(angle);
				error++;
			}
		}
	}

	// ペナルティエリアを避ける
	if (flag & MOVE_AVOID_PENALTY_AREA) {
		// 敵側
		if (target_x > FIELD_HEIGHT / 2 - PENALTY_AREA_HEIGHT - WHEEL_LENGTH && fabs(target_y) < PENALTY_AREA_WIDTH / 2 + WHEEL_LENGTH) {
			double angle = muAngle(data.goal.position.x + 3.0, data.goal.position.y, target_x, target_y);
			target_x += 0.01 * cos(angle);
			target_y += 0.01 * sin(angle);
			error++;
		}
		// 味方側
		if (target_x < -FIELD_HEIGHT / 2 + PENALTY_AREA_HEIGHT + WHEEL_LENGTH && fabs(target_y) < PENALTY_AREA_WIDTH / 2 + WHEEL_LENGTH) {
			double angle = muAngle(data.myGoal.position.x - 3.0, data.myGoal.position.y, target_x, target_y);
			target_x += 0.01 * cos(angle);
			target_y += 0.01 * sin(angle);
			error++;
		}
	}

	// ゴールエリアを避ける
	if (flag & MOVE_AVOID_GOAL_AREA) {
		// 敵側
		if (target_x > FIELD_HEIGHT / 2 - GOAL_AREA_HEIGHT - WHEEL_LENGTH && fabs(target_y) < GOAL_AREA_WIDTH / 2 + WHEEL_LENGTH) {
			double angle = muAngle(data.goal.position.x + 3.0, data.goal.position.y, target_x, target_y);
			target_x += 0.01 * cos(angle);
			target_y += 0.01 * sin(angle);
			error++;
		}
		// 味方側
		if (target_x < -FIELD_HEIGHT / 2 + GOAL_AREA_HEIGHT + WHEEL_LENGTH && fabs(target_y) < GOAL_AREA_WIDTH / 2 + WHEEL_LENGTH) {
			double angle = muAngle(data.myGoal.position.x - 3.0, data.myGoal.position.y, target_x, target_y);
			target_x += 0.01 * cos(angle);
			target_y += 0.01 * sin(angle);
			error++;
		}
	}

	// フィールド外を避ける
	if (flag & MOVE_AVOID_OUT_OF_FIELD) {
		// 目標位置がフィールド外なら修正
		if (fabs(target_x) > FIELD_HEIGHT / 2 - WHEEL_LENGTH || fabs(target_y) > FIELD_WIDTH / 2 - WHEEL_LENGTH) {
			double angle = muAngle(target_x, target_y, data.center.position.x, data.center.position.y);
			target_x += 0.01 * cos(angle);
			target_y += 0.01 * sin(angle);
			error++;
		}
	}

	// 引力ベクトル
	MuVector vec1 = muVector(target_x - data.position.x, target_y - data.position.y);

	// 斥力ベクトル
	MuVector vec2;

	// 障害物を回避
	if (flag & MOVE_AVOID_OBSTACLE) {
		// 回避係数
		const double k = 0.2;
		for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
			if (data.obstacles[j].distance > 0.0) {
				MuVector vec = muVector(data.obstacles[j].position.x - data.position.x, data.obstacles[j].position.y - data.position.y);
				vec /= pow2(muNorm(vec));
				vec *= k * muNorm(vec1);
				vec2 += vec;
			}
		}
	}

	// ボールを回避
	if (flag & MOVE_AVOID_BALL) {
		// 回避係数
		const double k = 0.6;

		// ボールが見える
		if (data.ball.distance > 0.0) {
			MuVector vec = muVector(data.ball.position.x - data.position.x, data.ball.position.y - data.position.y);
			vec /= pow2(muNorm(vec));
			vec *= k * muNorm(vec1);
			vec2 += vec;
		}
	}

	// 回避する必要があれば位置を修正
	if (muNorm(vec2) > 0.0) {
		MuVector vec3 = vec1 - vec2;
		target_x = data.position.x + vec3.x;
		target_y = data.position.y + vec3.y;
	}

	//double P1 = 10.0, D1 = 0.0;
	//double P2 = 6.5, D2 = 0.02; //20180504 町田
	double P1 = 5.0, D1 = 0.0;
	double P2 = 5.0, D2 = 0.02; //20180827 富永

	double dx, dy, dr, ux, uy, ur;
	static double last_dx, last_dy, last_dr;
	dx = target_x - data.position.x;
	dy = target_y - data.position.y;
	dr = muLimit2PI(r - data.position.angle);

	ux = (P1 * dx + D1 * (dx - last_dx) / (data.SRloopTime * 0.001));
	uy = (P1 * dy + D1 * (dy - last_dy) / (data.SRloopTime * 0.001));
	ur = (P2 * dr + D2 * (dr - last_dr) / (data.SRloopTime * 0.001));

	// 過去の
	last_dx = dx;
	last_dy = dy;
	last_dr = dr;

	// 指令速度を計算
	double omega = ur;
	double velocity = sqrt(ux*ux + uy*uy);
	double angle = muLimit2PI(atan2(uy, ux) - data.position.angle);

	// 目的地付近で減速
	double diff_distance = sqrt(dx*dx + dy*dy);
	const double threshold_distance = 0.2;
	if (diff_distance < threshold_distance) 
		velocity = 1.1 * diff_distance;

	// 目的角度付近で減速
	double diff_angle = dr;
	const double threshold_angle = 10.0 * DEG_TO_RAD;
	if (fabs(diff_angle) < threshold_angle)
		omega = diff_angle;

	// セットプレイ判定
	bool isMySetPlayPos = (data.action == Action::Position::MyKickOff || data.action == Action::Position::MyFreeKick || data.action == Action::Position::MyThrowIn || data.action == Action::Position::MyGoalKick || data.action == Action::Position::MyCornerKick || data.action == Action::Position::MyPenaltyKick || data.action == Action::Position::PassPractice || data.action == Action::Position::Demo || data.action == Action::Position::GameFuroOffence || data.action == Action::Position::GameFuroDefence);
	bool isMySetPlayRun = (data.action == Action::Run::MyKickOff || data.action == Action::Run::MyFreeKick || data.action == Action::Run::MyThrowIn || data.action == Action::Run::MyGoalKick || data.action == Action::Run::MyCornerKick || data.action == Action::Run::MyPenaltyKick || data.action == Action::Run::PassPractice || data.action == Action::Run::Demo || data.action == Action::Run::GameFuroOffence || data.action == Action::Run::GameFuroDefence);
	bool isMySetPlay = (isMySetPlayRun || isMySetPlayPos);
	bool isOppSetPlayPos = (data.action == Action::Position::OppKickOff || data.action == Action::Position::OppFreeKick || data.action == Action::Position::OppThrowIn || data.action == Action::Position::OppGoalKick || data.action == Action::Position::OppCornerKick || data.action == Action::Position::OppPenaltyKick);
	bool isOppSetPlayRun = (data.action == Action::Run::OppKickOff || data.action == Action::Run::OppFreeKick || data.action == Action::Run::OppThrowIn || data.action == Action::Run::OppGoalKick || data.action == Action::Run::OppCornerKick || data.action == Action::Run::OppPenaltyKick);
	bool isOppSetPlay = (isOppSetPlayRun || isOppSetPlayPos);
	bool isSetPlay = (isMySetPlay || isOppSetPlay || data.action == Action::DropBall || data.action == Action::MyGoal || data.action == Action::OppGoal);

	// セットプレイ時は減速
	if (isSetPlay) {
		//セットプレイのときの速度制限の追加 （いれくなくてよさそう　武村）
		//セットプレイになったときに速度が遅くなるかを判断するために実験的に導入 (2017/05/03)
		//velocity = 0.5;
	}

	//ボールゲット時は角速度減速
	const double	LIMIT_OMEGA_BALLGET = 6.0;
	const double	LIMIT_VELOCITY_BALLGET = 1.0;

	if (data.ballget == 1){
		if (omega > LIMIT_OMEGA_BALLGET) {
			omega = LIMIT_OMEGA_BALLGET;
		}
		else if (omega < -LIMIT_OMEGA_BALLGET) {
			omega = -LIMIT_OMEGA_BALLGET;
		}
	}
	if (data.ballget == 1){
		if (omega > LIMIT_VELOCITY_BALLGET) {
			omega = LIMIT_VELOCITY_BALLGET;
		}
		else if (omega < -LIMIT_VELOCITY_BALLGET) {
			omega = -LIMIT_VELOCITY_BALLGET;
		}
	}
	data.moveto_position.x = x;
	data.moveto_position.y = y;
	data.moveto_position.angle = r;

	// 動く
	move(velocity, angle, omega);

	// 目的地の到着したかな?
	if (diff_distance < threshold_distance && fabs(diff_angle) < threshold_angle) 
		return 1;
	else 
		return 0;
}

// --------------------------------------------------------------------------
// Behavior::movetoforballget_avi(データ, X座標, Y座標、角度R, 回避フラグ)
// XYで目標地点を指定
// 戻り値 1:着いたよ 0:まだだよ
// --------------------------------------------------------------------------

int Behavior::moveto_forballget_avi(Data &data, double x, double y, double r, double v, int flag)
{
	// マルチスレッド無効時
	if (data.SRloopTime == -1.0) {
		data.SRloopTime = data.loopTime;
	}

	double target_x = x;
	double target_y = y;

	double obstacle_size = 2.0;// 1.0; //障害物サイズ
	double my_size = 1.0;//1.0;       //自分のサイズ
	double makespace = (obstacle_size + my_size) / 2.0;// 障害物と自分のサイズ


	//目標値と自己位置との距離
	double dist_tgt2me = muDistance(target_x, target_y, data.position.x, data.position.y);
	//障害物を避けるための閾値[rad]
	double th_obstacles_angle = 0.0;

	//自分から見た障害物の角度
	double angle_obs2me = muAngle(data.position.x, data.position.y, data.obstacles[0].position.x, data.obstacles[0].position.y);
	double angle_tgt2me = muAngle(data.position.x, data.position.y, target_x, target_y);
	double angle_bw_tgt2obs = angle_tgt2me - angle_obs2me;
	double obs2me_x, obs2me_y; //obs2me_x, yはロボット座標系
	//double obs_x, obs_y;  //obs_x, yは絶対座標系

	// Sonoda 2018/05/05 --------------------------------------------------------------////
	//const double Gpdis = 2.0, Gddis = 0.1, Gv = 0.3; // Gpdis：位置偏差比例ゲイン，Gddis：位置偏差微分ゲイン，Gv：速度比例ゲイン　
	//const double Gpphi = 2.0, Gdphi = 0.1, Gw = 0.1; // Gpphi：角度偏差比例ゲイン，Gdphi：角度偏差微分ゲイン，Gw：角速度比例ゲイン

	const double GG = 1.5;
	const double Gpdis = 2.0/GG, Gddis = 0.3/GG, Gv = 0.3*0.5*GG; // Gpdis：位置偏差比例ゲイン，Gddis：位置偏差微分ゲイン，Gv：速度比例ゲイン　
	const double Gpphi = 4.0 / GG, Gdphi = 0.1 / GG, Gw = 0.1 * GG; // Gpphi：角度偏差比例ゲイン，Gdphi：角度偏差微分ゲイン，Gw：角速度比例ゲイン


	const double Td = 0.15;
	const double myu = 0.1;
	double T = data.SRloopTime * 1.0e-3;

	const double ballGetOffset = 0.3; // [m]

	// 離散系数
	double K;
	if (T > 0.0) {
		K = 2.0 * Td / T;
	}
	else {
		K = 0.0;
	}

	Position Pb, Pr;
	Vector Vb, Vr;

	// positon
	Pb.x = data.ball.distance*cos(data.ball.angle);
	Pb.y = data.ball.distance*sin(data.ball.angle);
	Pb.angle = data.ball.angle;

	Pr.x = 0.0;
	Pr.y = 0.0;

	Position Dbr, ebr;

	// 位置偏差（ベクトル）
	Dbr.x = Pb.x - Pr.x;
	Dbr.y = Pb.y - Pr.y;

	// 位置偏差（スカラ）
	double dlen = sqrt(Dbr.x*Dbr.x + Dbr.y*Dbr.y);
	static double ddlen = 0.0;

	// 単位ベクトル
	ebr.x = Dbr.x / (dlen + 1.0e-6);
	ebr.y = Dbr.y / (dlen + 1.0e-6);


	static Position oldPr, oldPb;
	static Vector oldVr, oldVb;

	// velocity(world)
	Vr.x = ((K*myu - 1.0)*oldVr.x + K * (Pr.x - oldPr.x)) / (1.0 + K * myu);
	Vr.y = ((K*myu - 1.0)*oldVr.y + K * (Pr.y - oldPr.y)) / (1.0 + K * myu);

	oldVr = Vr;

	Vb.x = ((K*myu - 1.0)*oldVb.x + K * (Pb.x - oldPb.x)) / (1.0 + K * myu);
	Vb.y = ((K*myu - 1.0)*oldVb.y + K * (Pb.y - oldPb.y)) / (1.0 + K * myu);

	oldVb = Vb;
	//Vr = data.speed; // ロボット
	//Vb = data.ball.speed; // ボール

	// 単位ベクトル方向の速度成分
	double vbx = (ebr.x * Vb.x) + (ebr.y * Vb.y);
	double vrx = (ebr.x * Vr.x) + (ebr.y * Vr.y);

	Position sbr;

	// 直交ベクトル
	sbr.x = -ebr.y;
	sbr.y = ebr.x;

	// 直交ベクトル方向の速度成分
	double vby = (sbr.x * Vb.x) + (sbr.y * Vb.y);
	double vry = (sbr.x * Vr.x) + (sbr.y * Vr.y);

	//avi試行錯誤
	if (vbx > v) vbx = v;
	if (vrx > v) vbx = v;
	if (vby > v) vbx = v;
	if (vby > v) vbx = v;

	static double dDdis = 0.0;

	// 位置偏差微分
	double Ddis = Gddis / (1.0 + K * myu) * ((K*myu - 1)*dDdis + K * (dlen - ddlen));
	dDdis = Ddis; // 更新
	ddlen = dlen; // 更新

	// 位置比例微分＋速度比例
	double ud = Ddis + Gpdis * (dlen + ballGetOffset) + Gv * vbx; // dlenにボール直径分ぐらいオフセット(ballGetOffset)を加算したほうがよいかも？試してみてね。（園田）

	double dx, dy, dr, ux, uy, ur;

	// ロボット座標へ操作量を変換
	double erx = ebr.x;//(ebr.x * cos(-Pr.angle) - ebr.y * sin(-Pr.angle));
	double ery = ebr.y;//(ebr.x * sin(-Pr.angle) + ebr.y * cos(-Pr.angle));

	ux = ud * erx;
	uy = ud * ery;

	// 角度偏差導出
	double phi = atan2(ery, erx);

	// 角速度導出
	double w = dlen * (vby - vrx);

	static double dphi = 0.0;
	static double dDphi = 0.0;

	// 角度偏差微分
	double Dphi = Gdphi / (1.0 + K * myu) * ((K*myu - 1)*dDphi + K * (phi - dphi));
	dDphi = Dphi; // 更新
	dphi = phi; // 更新

	//　角度比例微分＋角速度比例
	ur = Dphi + Gpphi * phi + Gw * w;

	data.hardware.com.motor.vx = ux;
	data.hardware.com.motor.vy = uy;
	data.hardware.com.motor.vr = ur;


	// 指令速度を計算
	double omega = ur;
	double velocity = ud;
	double angle = phi;

	data.moveto_position.x = x;
	data.moveto_position.y = y;
	data.moveto_position.angle = r;

	// 動く
	move(velocity, angle, omega);


	// 目的地の到着したかな?
	if (data.haveBall == 1)
		return 1;
	else
		return 0;

}



// --------------------------------------------------------------------------
// Behavior::movetoforballget(データ, X座標, Y座標、角度R, 回避フラグ)
// XYで目標地点を指定
// 戻り値 1:着いたよ 0:まだだよ
// --------------------------------------------------------------------------
#define BALLGET_SONODA_TYPE

#ifdef BALLGET_SONODA_TYPE

int Behavior::moveto_forballget(Data &data, double x, double y, double r, int flag)
{
	// マルチスレッド無効時
	if (data.SRloopTime == -1.0){
		data.SRloopTime = data.loopTime;
	}

	double target_x = x;
	double target_y = y;

	double obstacle_size = 2.0;// 1.0; //障害物サイズ
	double my_size = 1.0;//1.0;       //自分のサイズ
	double makespace = (obstacle_size + my_size) / 2.0;// 障害物と自分のサイズ


	//目標値と自己位置との距離
	double dist_tgt2me = muDistance(target_x, target_y, data.position.x, data.position.y);
	//障害物を避けるための閾値[rad]
	double th_obstacles_angle = 0.0;

	//自分から見た障害物の角度
	double angle_obs2me = muAngle(data.position.x, data.position.y, data.obstacles[0].position.x, data.obstacles[0].position.y);
	double angle_tgt2me = muAngle(data.position.x, data.position.y, target_x, target_y);
	double angle_bw_tgt2obs = angle_tgt2me - angle_obs2me;
	double obs2me_x, obs2me_y; //obs2me_x, yはロボット座標系
	//double obs_x, obs_y;  //obs_x, yは絶対座標系

	// Sonoda 2018/05/05 --------------------------------------------------------------////
	//const double Gpdis = 2.0, Gddis = 0.1, Gv = 0.3; // Gpdis：位置偏差比例ゲイン，Gddis：位置偏差微分ゲイン，Gv：速度比例ゲイン　
	//const double Gpphi = 2.0, Gdphi = 0.1, Gw = 0.1; // Gpphi：角度偏差比例ゲイン，Gdphi：角度偏差微分ゲイン，Gw：角速度比例ゲイン

	const double Gpdis = 2.0, Gddis = 0.0, Gv = 0.0; // Gpdis：位置偏差比例ゲイン，Gddis：位置偏差微分ゲイン，Gv：速度比例ゲイン　
	const double Gpphi = 4.0, Gdphi = 1.0, Gw = 0.0; // Gpphi：角度偏差比例ゲイン，Gdphi：角度偏差微分ゲイン，Gw：角速度比例ゲイン


	const double Td = 0.15;
	const double myu = 0.1;
	double T = data.SRloopTime * 1.0e-3;

	const double ballGetOffset = 0.3; // [m]

	// 離散系数
	double K;
	if (T > 0.0){
		K = 2.0 * Td / T;
	}
	else{
		K = 0.0;
	}

	Position Pb, Pr;
	Vector Vb, Vr;

	// positon
	Pb.x = data.ball.distance*cos(data.ball.angle);
	Pb.y = data.ball.distance*sin(data.ball.angle);
	Pb.angle = data.ball.angle;

	Pr.x = 0.0;
	Pr.y = 0.0;

	Position Dbr, ebr;

	// 位置偏差（ベクトル）
	Dbr.x = Pb.x - Pr.x;
	Dbr.y = Pb.y - Pr.y;

	// 位置偏差（スカラ）
	double dlen = sqrt(Dbr.x*Dbr.x + Dbr.y*Dbr.y);
	static double ddlen = 0.0;

	// 単位ベクトル
	ebr.x = Dbr.x / (dlen + 1.0e-6);
	ebr.y = Dbr.y / (dlen + 1.0e-6);


	static Position oldPr, oldPb;
	static Vector oldVr, oldVb;

	// velocity(world)
	Vr.x = ((K*myu - 1.0)*oldVr.x + K*(Pr.x - oldPr.x)) / (1.0 + K*myu);
	Vr.y = ((K*myu - 1.0)*oldVr.y + K*(Pr.y - oldPr.y)) / (1.0 + K*myu);

	oldVr = Vr;

	Vb.x = ((K*myu - 1.0)*oldVb.x + K*(Pb.x - oldPb.x)) / (1.0 + K*myu);
	Vb.y = ((K*myu - 1.0)*oldVb.y + K*(Pb.y - oldPb.y)) / (1.0 + K*myu);

	oldVb = Vb;
	//Vr = data.speed; // ロボット
	//Vb = data.ball.speed; // ボール

	// 単位ベクトル方向の速度成分
	double vbx = (ebr.x * Vb.x) + (ebr.y * Vb.y);
	double vrx = (ebr.x * Vr.x) + (ebr.y * Vr.y);

	Position sbr;

	// 直交ベクトル
	sbr.x = -ebr.y;
	sbr.y = ebr.x;

	// 直交ベクトル方向の速度成分
	double vby = (sbr.x * Vb.x) + (sbr.y * Vb.y);
	double vry = (sbr.x * Vr.x) + (sbr.y * Vr.y);

	static double dDdis = 0.0;

	// 位置偏差微分
	double Ddis = Gddis / (1.0 + K*myu) * ((K*myu - 1)*dDdis + K*(dlen - ddlen));
	dDdis = Ddis; // 更新
	ddlen = dlen; // 更新

	// 位置比例微分＋速度比例
	double ud = Ddis + Gpdis * (dlen + ballGetOffset) + Gv * vbx; // dlenにボール直径分ぐらいオフセット(ballGetOffset)を加算したほうがよいかも？試してみてね。（園田）

	double dx, dy, dr, ux, uy, ur;

	// ロボット座標へ操作量を変換
	double erx = ebr.x;//(ebr.x * cos(-Pr.angle) - ebr.y * sin(-Pr.angle));
	double ery = ebr.y;//(ebr.x * sin(-Pr.angle) + ebr.y * cos(-Pr.angle));

	ux = ud*erx;
	uy = ud*ery;

	// 角度偏差導出
	double phi = atan2(ery, erx);

	// 角速度導出
	double w = dlen * (vby - vrx);

	static double dphi = 0.0;
	static double dDphi = 0.0;

	// 角度偏差微分
	double Dphi = Gdphi / (1.0 + K*myu) * ((K*myu - 1)*dDphi + K*(phi - dphi));
	dDphi = Dphi; // 更新
	dphi = phi; // 更新

	//　角度比例微分＋角速度比例
	ur = Dphi + Gpphi * phi + Gw * w;

	data.hardware.com.motor.vx = ux;
	data.hardware.com.motor.vy = uy;
	data.hardware.com.motor.vr = ur;


	// 指令速度を計算
	double omega = ur;
	double velocity = ud;
	double angle = phi;

	data.moveto_position.x = x;
	data.moveto_position.y = y;
	data.moveto_position.angle = r;

	// 動く
	move(velocity, angle, omega);


	// 目的地の到着したかな?
	if (data.haveBall == 1)
		return 1;
	else 
		return 0;

}

#else

int Behavior::moveto_forballget(Data &data, double x, double y, double r, int flag)
{
	// マルチスレッド無効時
	if (data.SRloopTime == -1.0){
		data.SRloopTime = data.loopTime;
	}

	double target_x = x;
	double target_y = y;

	double obstacle_size = 2.0;// 1.0; //障害物サイズ
	double my_size = 1.0;//1.0;       //自分のサイズ
	double makespace = (obstacle_size + my_size) / 2.0;// 障害物と自分のサイズ


	//目標値と自己位置との距離
	double dist_tgt2me = muDistance(target_x, target_y, data.position.x, data.position.y);
	//障害物を避けるための閾値[rad]
	double th_obstacles_angle = 0.0;

	//自分から見た障害物の角度
	double angle_obs2me = muAngle(data.position.x, data.position.y, data.obstacles[0].position.x, data.obstacles[0].position.y);
	double angle_tgt2me = muAngle(data.position.x, data.position.y, target_x, target_y);
	double angle_bw_tgt2obs = angle_tgt2me - angle_obs2me;
	double obs2me_x, obs2me_y; //obs2me_x, yはロボット座標系
	//double obs_x, obs_y;  //obs_x, yは絶対座標系

	if (data.obstacles[0].distance > 0.0)
	{
		th_obstacles_angle = atan2(makespace, data.obstacles[0].distance);
		obs2me_x = data.obstacles[0].distance *  cos(angle_obs2me);
		obs2me_y = data.obstacles[0].distance *  sin(angle_obs2me);
	}
	else
	{
		//障害物がないときは、引数をそのまま目標値として使用する
		// このときにボールを利用してはだめ！！ (2017/05/03  武村追記）
		target_x = x;
		target_y = y;
	}

	double angle_avoidance = atan2(makespace, data.obstacles[0].distance);
	double sign = 1.0;

	if (angle_bw_tgt2obs < 0.0)
		sign = -1.0;
	else
		sign = 1.0;

	//最近傍の障害物に対して
	for (int j = 0; j < 1; j++) {
		//ターゲットが障害物より遠い場合
		if (data.ball.distance > 1.0)
		{
			if (data.obstacles[0].distance < dist_tgt2me)
			{
				if (fabs(angle_bw_tgt2obs) < th_obstacles_angle)
				{
					target_x = data.position.x + cos(sign*angle_avoidance)*obs2me_x - sin(sign*angle_avoidance)*obs2me_y;
					target_y = data.position.y + sin(sign*angle_avoidance)*obs2me_x + cos(sign*angle_avoidance)*obs2me_y;
				}
				else
				{
					//障害物よりターゲットが近いときはターゲットを目標値とする。
					target_x = x;
					target_y = y;
				}
			}
			else
			{
			}
		}
		else
		{
			target_x = x;
			target_y = y;
		}
	}

	data.moveto_position.x = target_x;
	data.moveto_position.y = target_y;
	data.moveto_position.angle = angle_avoidance;
	int error = 0;

	//const double P1 = 3.0, KI1 = 0.01, D1 = 0.3;              //20170825 町田
	const double P1 = 1.8, KI1 = 0.0, D1 = 0.4;              //20171202 町田
	//const double P1 = 0.0, KI1 = 0.0, D1 = 0.0;                  //ゲイン調整用
	/*const double P2 = 3.0, D2 = 0.5;*/
	//const double P2 = 10.0, D2 = 2.0;//20170601
	//const double P2 = 0.6, D2 = 0.1;                              //20170715 町田
	const double P2 = 3.8, D2 = 0.01;                              //20170825 町田
	double dx, dy, dr, ux, uy, ur;
	static double last_dx = 0.0;
	static double last_dy = 0.0;
	static double last_dr = 0.0;

	static double sum_error_x = 0.0;
	static double sum_error_y = 0.0;
	dx = target_x - (data.position.x - haveBall.distance * cos(data.position.angle));
	dy = target_y - (data.position.y - haveBall.distance * sin(data.position.angle));
	sum_error_x += dx;
	sum_error_y += dy;
	dr = muLimit2PI(r - data.position.angle);
	ux = (P1 * dx + KI1 * (sum_error_x)+D1 * (dx - last_dx) / (data.SRloopTime * 0.001));
	//data.hardware.motors.test.vx = ux;
	//data.hardware.motors.cn.vx = ux;
	data.hardware.com.motor.vx = ux;
	uy = (P1 * dy + KI1 * (sum_error_y)+D1 * (dy - last_dy) / (data.SRloopTime * 0.001));
	//data.hardware.motors.test.vy = uy;
	//data.hardware.motors.cn.vy = uy;
	data.hardware.com.motor.vy = uy;
	ur = (P2 * dr + D2 * (dr - last_dr) / (data.SRloopTime * 0.001));
	//data.hardware.motors.test.vr = ur;
	//data.hardware.motors.cn.vr = ur;
	data.hardware.com.motor.vr = ur;


	//printf("ux = %3.2f", ux);

	// 過去の
	last_dx = dx;
	last_dy = dy;
	last_dr = dr;

	// 指令速度を計算
	double omega = ur;
	double velocity = sqrt(ux*ux + uy*uy);
	double angle = muLimit2PI(atan2(uy, ux) - data.position.angle);


	// 目的地付近で減速
	double diff_distance = sqrt(dx*dx + dy*dy);
	double diff_angle = dr;
	const double threshold_distance = 0.2;
	const double threshold_angle = 10.0 * DEG_TO_RAD;

	//ボールゲット時は角速度減速

	const double	LIMIT_OMEGA_BALLGET = 5.0;

	if (data.ballget == 1){
		if (omega > LIMIT_OMEGA_BALLGET) {
			omega = LIMIT_OMEGA_BALLGET;
		}
		else if (omega < -LIMIT_OMEGA_BALLGET) {
			omega = -LIMIT_OMEGA_BALLGET;
		}
	}



	data.moveto_position.x = x;
	data.moveto_position.y = y;
	data.moveto_position.angle = r;

	if (data.haveBall == 1)
	{
		sum_error_x = 0.0;
		sum_error_y = 0.0;
	}
	else
	{
		if (sum_error_x > 100)
			sum_error_x = 100;
		else if (sum_error_x < -100)
			sum_error_x = -100;
		else
			;

		if (sum_error_y > 100)
			sum_error_y = 100;
		else if (sum_error_y < -100)
			sum_error_y = -100;
		else
			;
	}

	// 動く
	move(velocity, angle, omega);



	// 目的地の到着したかな?
	//if (diff_distance < threshold_distance && fabs(diff_angle) < threshold_angle)
	if (data.haveBall == 1){
		return 1;
	}
	else return 0;

}

#endif
// --------------------------------------------------------------------------
// Behavior::moveto_subtarget(データ, X座標, Y座標、角度R, 回避フラグ)
// XYで目標地点を指定
// 戻り値 1:着いたよ 0:まだだよ
// --------------------------------------------------------------------------
int Behavior::moveto_subtarget(Data &data, double x, double y, double r, int flag)
{
	double a[MAX_OBSTACLE_NUM] = { 0.0 };
	double b[MAX_OBSTACLE_NUM] = { 0.0 };
	double alpha[MAX_OBSTACLE_NUM] = { 0.0 };

	double rr = 0.5;
	double ri = 0.5;
	MuVector t = muVector(x, y);
	MuVector or = muVector(data.position.x, data.position.y);

	for (int i = 0; i < MAX_OBSTACLE_NUM; i++) {
		if (data.obstacles[i].distance > 0.0) {
			MuVector oi = muVector(data.obstacles[i].position.x, data.obstacles[i].position.y);
			a[i] = muDot(t - or, oi - or) / muNorm(t - or);
			b[i] = muCross(t - or, oi - or) / muNorm(t - or);
			//a[i] = data.obstacles[i].distance * cos(data.obstacles[i].angle);
			//b[i] = data.obstacles[i].distance * sin(data.obstacles[i].angle);
			//printf("a[%d] = %3.2f, b[%d] = %3.2f\n", i, a[i], i, b[i]);
		}
	}

	double b_plus = 0.0, b_minus = 0.0;
	double max_b_plus = 0.0, max_b_minus = 0.0;
	for (int i = 0; i < MAX_OBSTACLE_NUM; i++) {
		if (data.obstacles[i].distance > 0.0) {
			if (b[i] > 0) {
				if (fabs(b[i] + rr) > max_b_plus) {
					max_b_plus = fabs(b[i] + rr);
					b_plus = b[i];
				}
				//if (b[i] > b_plus) b_plus = b[i];
			}
			if (b[i] < 0) {
				if (fabs(b[i] - rr) > max_b_minus) {
					max_b_minus = fabs(b[i] - rr);
					b_minus = b[i];
				}
				//if (b[i] < b_minus) b_minus = b[i];
			}
		}
	}

	for (int i = 0; i < MAX_OBSTACLE_NUM; i++) {
		if (data.obstacles[i].distance > 0.0) {
			double sign = (b_minus - b_plus > 0) ? 1.0 : -1.0;
			MuVector oi = muVector(data.obstacles[i].position.x, data.obstacles[i].position.y);
			alpha[i] = atan2(b[i], a[i]) + sign * asin((rr + ri) / muNorm(oi - or));
		}
	}

	int j = 0;
	double max_alpha = 0.0;
	for (int i = 0; i < MAX_OBSTACLE_NUM; i++) {
		if (data.obstacles[i].distance > 0.0) {
			if (alpha[i] > max_alpha) {
				alpha[i] = max_alpha;
				j = i;
			}
		}
	}

	MuVector oa = muVector(data.obstacles[j].position.x, data.obstacles[j].position.y);
	MuVector tmp = (t - or);
	tmp *= muNorm(oa - or);
	tmp /= muNorm(t - or);

	MuPoint s;
	s.x = or.x + tmp.x * cos(alpha[j]) - tmp.y * sin(alpha[j]);
	s.y = or.y + tmp.x * sin(alpha[j]) + tmp.y * cos(alpha[j]);

	//printf("x =%3.2f, y =%3.2f, sx =%3.2f, sy =%3.2f\n", x, y, s.x, s.y); moeko
	return moveto(data, s.x, s.y, 0.0, false);
}

// --------------------------------------------------------------------------
// Behavior::moveto(データ, 位置, 回避フラグ)
// XYで目標地点を指定
// 戻り値 1:着いたよ 0:まだだよ
// --------------------------------------------------------------------------
int Behavior::moveto(Data &data, Position &target, int flag)
{
	return moveto(data, target.x, target.y, target.angle, flag);
}

// --------------------------------------------------------------------------
// Behavior::moveto(データ, 位置, 回避フラグ)
// XYで目標地点を指定
// 戻り値 1:着いたよ 0:まだだよ
// --------------------------------------------------------------------------
int Behavior::moveto_forballget(Data &data, Position &target, int flag)
{
	return moveto_forballget(data, target.x, target.y, target.angle, flag);
}



// --------------------------------------------------------------------------
// Behavior::home(データ, フラグ)
// ホームポジションに移動
// 戻り値 1:着いたよ 0:まだだよ
// --------------------------------------------------------------------------
int Behavior::home(Data &data, int flag)
{
	//printf("Go Home\n");
	int num = 0;
	int result = 0;

	// プレイヤーを数える
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) num++;
	}



	///********************************************************************************/
	///*高木追加（ホームポジションに戻っているかの確認のためこちらのプログラムで確認）*/

	switch (data.role){
	case Role::Alpha:
		result = moveto(data, ALPHA_HOME_POSITION_X, ALPHA_HOME_POSITION_Y, 0.0, flag);
		break;
	case Role::Beta:
		result = moveto(data, BETA_HOME_POSITION_X, BETA_HOME_POSITION_Y, flag);
		break;
	case Role::Gamma:
		result = moveto(data, GAMMA_HOME_POSITION_X, GAMMA_HOME_POSITION_Y, 0.0, flag);
		break;
	case Role::Delta:
		result = moveto(data, DELTA_HOME_POSITION_X, DELTA_HOME_POSITION_Y, 0.0, flag);
		break;
	default:
		result = moveto(data, EPSHILON_HOME_POSITION_X, EPSHILON_HOME_POSITION_Y, 0.0, flag);
		break;
	}

	return result;


	///********************************************************************************/


	//// プレイヤー数に合わせて位置調整
	//switch (num) {
	//	// Alpha
	//case 0:
	//	switch (data.role) {
	//	case Role::Alpha:
	//		result = moveto(data, ALPHA_HOME_POSITION_X, ALPHA_HOME_POSITION_Y, 0.0, flag);
	//		break;
	//	default:
	//		result = moveto(data, EPSHILON_HOME_POSITION_X, EPSHILON_HOME_POSITION_Y, 0.0, flag);
	//		break;
	//	}
	//	break;
	//	// Alpha + Beta
	//case 1:
	//	switch (data.role) {
	//	case Role::Alpha:
	//		result = moveto(data, ALPHA_HOME_POSITION_X - 1.0, ALPHA_HOME_POSITION_Y + 2.0, 0.0, flag);
	//		break;
	//	case Role::Beta:
	//		result = moveto(data, DELTA_HOME_POSITION_X + 2.0, DELTA_HOME_POSITION_Y - 2.0, 0.0, flag);
	//		break;
	//	default:
	//		result = moveto(data, EPSHILON_HOME_POSITION_X, EPSHILON_HOME_POSITION_Y, 0.0, flag);
	//		break;
	//	}
	//	break;
	//	// Alpha + Beta + Gamma
	//case 2:
	//	switch (data.role) {
	//	case Role::Alpha:
	//		result = moveto(data, ALPHA_HOME_POSITION_X - 1.0, ALPHA_HOME_POSITION_Y + 2.0, 0.0, flag);
	//		break;
	//	case Role::Beta:
	//		result = moveto(data, BETA_HOME_POSITION_X + 2.0, BETA_HOME_POSITION_Y - 2.0, 0.0, flag);
	//		break;
	//	case Role::Gamma:
	//		result = moveto(data, DELTA_HOME_POSITION_X, DELTA_HOME_POSITION_Y - 1.0, 0.0, flag);
	//		break;
	//	default:
	//		result = moveto(data, EPSHILON_HOME_POSITION_X, EPSHILON_HOME_POSITION_Y, 0.0, flag);
	//		break;
	//	}
	//	break;
	//	// Alpha + Beta + Gamma + Delta
	//default:
	//	switch (data.role) {
	//	case Role::Alpha:
	//		result = moveto(data, ALPHA_HOME_POSITION_X, ALPHA_HOME_POSITION_Y, 0.0, flag);
	//		break;
	//	case Role::Beta:
	//		result = moveto(data, BETA_HOME_POSITION_X, BETA_HOME_POSITION_Y, 0.0, flag);
	//		break;
	//	case Role::Gamma:
	//		result = moveto(data, GAMMA_HOME_POSITION_X, GAMMA_HOME_POSITION_Y, 0.0, flag);
	//		break;
	//	case Role::Delta:
	//		result = moveto(data, DELTA_HOME_POSITION_X, DELTA_HOME_POSITION_Y, 0.0, flag);
	//		break;
	//	default:
	//		result = moveto(data, EPSHILON_HOME_POSITION_X, EPSHILON_HOME_POSITION_Y, 0.0, flag);
	//		break;
	//	}
	//	break;
	//}

	//return result;
}
// --------------------------------------------------------------------------
// Behavior::turnAroundPoint(Data &data, MuPoint center, MuPolar target)
// centerで指定した点を中心に、中心を向きながら円弧を描くように目標点に向かう
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::turnAroundPoint(Data &data, MuPoint center, MuPolar target)
{
	const double    TURN_GAIN = 1.0;
	const double    SURGE_GAIN = 1.0, SWAY_GAIN = 1.2;

	/*** 回転制御 **/
	double target_angle = muAngle(data.position, center);
	double diff_theta = muLimit2PI(target_angle - data.position.angle);
	double omega = TURN_GAIN * diff_theta;

	/*** 並進制御 ***/
	// ロボット座標を、ワールド座標から回転中心の座標系に変換
	MuPoint robot_pos_xy = data.position - center, origin = muPoint(0.0, 0.0);
	double distance = muDistance(robot_pos_xy, origin), angle = atan2(robot_pos_xy.y, robot_pos_xy.x);
	MuPolar    robot_pos_polar = muPolar(distance, angle);

	// 偏差の算出
	MuPolar diff_polar = target - robot_pos_polar;
	diff_polar.angle = muLimit2PI(diff_polar.angle);
	double  diff_surge = -diff_polar.distance, diff_sway = -target.distance * diff_polar.angle;

	MuVector velocity_world = muVector(SURGE_GAIN * diff_surge, SWAY_GAIN * diff_sway); // ワールド座標系での速度

	//ロボット座標系の速度に変換
	double vx = velocity_world.x * cos(diff_theta) - velocity_world.y * sin(diff_theta);
	double vy = velocity_world.x * sin(diff_theta) + velocity_world.y * cos(diff_theta);
	MuVector velocity_robot = muVector(vx, vy);

	move(muNorm(velocity_robot), muTheta(velocity_robot), omega);

}


// --------------------------------------------------------------------------
// Behavior::turnAroundBall(Data &data, MuPoint center, MuPolar target)
// Ballを中心に、目標角度に向く
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::turnAroundBall(Data &data, double target_angle)
{
	const double KP = 1.2;
	double r = 0.35;
	double vy = -KP * (muLimit2PI(target_angle - data.position.angle));
	double omega = -vy / r;
	double sign;
	if (vy < 0.0){
		sign = -1;
	}
	else{
		sign = 1;
	}
	move(fabs(vy), sign * M_PI / 2, omega);
}


// --------------------------------------------------------------------------
// Behavior::turnAroundBall_for_pass(Data &data)
// セットプレー時に回転
// Ballを中心に、目標角度に向く 
// 戻り値 なし
// --------------------------------------------------------------------------

int Behavior::turnAroundBall_for_pass(Data &data, double target, double degree)
{
	//ロボットを中心に回転
	/*
	const double P1 = 1.2, D1 = 0.0;
	const double P2 = 1.0, D2 = 0.2;
	static double last_dr;
	double r = 0.35;
	double vy = -(P1 * target);
	double omega = (P2 * target + D2 * (target - last_dr) / (data.SRloopTime * 0.001)) / r;
	double sign;
	const double threshold_angle = 2 * DEG_TO_RAD;

	// 過去の
	last_dr = target;

	if (vy < 0.0){
	sign = -1;
	}
	else{
	sign = 1;
	}
	move(0, sign * M_PI / 2, omega);
	if (fabs(target) < threshold_angle) return 1;
	else return 0;
	*/

	//ballを中心に回転
	const double P1 = 0.5, D1 = 0.0;
	const double P2 = 0.5, D2 = 0.0;
	static double last_dr;
	double r = 0.35;
	double vy = -(P1 * target);
	double omega = (P2 * target + D2 * (target - last_dr) / (data.SRloopTime * 0.001)) / r;
	double sign;
	double threshold_angle = degree * DEG_TO_RAD;

	// 過去の
	last_dr = target;

	if (vy < 0.0){
		sign = -1;
	}
	else{
		sign = 1;
	}
	move(fabs(vy), sign * M_PI / 2, omega);
	if (fabs(target) < threshold_angle) return 1;
	else return 0;

}

// --------------------------------------------------------------------------
// Behavior::turnAroundBall_for_pass(Data &data)
// セットプレー時に回転
// Ballを中心に、目標角度に向く 
// 戻り値 なし
// --------------------------------------------------------------------------

int Behavior::attacker_aim_turnAroundBall(Data &data, double target_angle)
{

	//ballを中心に回転
	const double P1 = 0.9, D1 = 0.0;
	const double P2 = 0.9, D2 = 0.0;
	static double last_dr;
	double r = 0.35;
	double target = muLimit2PI(target_angle - data.position.angle);
	double vy = -(P1 * target);
	double omega = (P2 * target + D2 * (target - last_dr) / (data.SRloopTime * 0.001)) / r;
	double sign;
	const double threshold_angle = 8.0 * DEG_TO_RAD;

	// 過去の
	last_dr = target;

	if (vy < 0.0){
		sign = -1;
	}
	else{
		sign = 1;
	}
	move(fabs(vy), sign * M_PI / 2, omega);
	if (fabs(target) < threshold_angle) return 1;
	else return 0;

}

// --------------------------------------------------------------------------
// Behavior::attacker_aim_shoot(Data &data)
// セットプレー時に回転
// Ballを中心に、目標角度に向く 
// 戻り値 なし
// --------------------------------------------------------------------------

void Behavior::attacker_aim_kick(Data &data, int kicker_power, int kicker_height)
{
	static int turn_flag;

	data.hardware.variablekicker.height = kicker_height;

	//狙いを定めて蹴る attacker.positon.angleは絶対角
	if (attacker_aim_turnAroundBall(data, winner.positon.angle) == 0){
		//角度の閾値以内に入らなければ最初からカウントし直し
		turn_flag = 0;
	}
	else{
		turn_flag++;
	}
	if (turn_flag == 1){
		//hardware.kicker.power = KICKER_MIN_POWER;
		WiiRumble(1000);
		hardware.kicker.power = kicker_power;
	}

}