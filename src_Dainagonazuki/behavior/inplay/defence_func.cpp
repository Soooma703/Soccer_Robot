#include "./defence.h"

// 他の味方（DF）の移動目標が決定しているかの判断用フラグ
int moveflag[MAX_ROBOT_NUM] = { 0 };

// --------------------------------------------------------------------------
// Behavior::BlockShootline(データ, ブロックする対象（シューター）の位置データ, ブロック対象の何m手前に位置するか)
// 敵のシュートラインをブロックする移動地点を算出
// 戻り値 位置データ
// --------------------------------------------------------------------------
Position Behavior::BlockShootline(Data &data, Position ps, double r) {

	/*/
	if (data.color == 0) {
	switch(data.role) {
	case Role::Beta:
	printf("Betaは(%.2f, %.2f)のシュートを守るぞ\n", ps.x, ps.y);
	break;
	case Role::Gamma:
	printf("Gammaは(%.2f, %.2f)のシュートを守るぞ\n", ps.x, ps.y);
	break;
	case Role::Delta:
	printf("Deltaは(%.2f, %.2f)のシュートを守るぞ\n", ps.x, ps.y);
	break;
	default:
	break;
	}
	}//*/

	// 目標点
	Position target;

	// 直線パラメータの取得
	LineParameter line = getLineParameter(ps, data.myGoal.position);

	// 内積の計算
	double dot = getDotFromPoint(ps, data.position, ps, data.myGoal.position);
	// 直線までの距離の計算
	double d = getDistanceToLine(data.position, line);

	double k = (line.a*data.position.x + line.b*data.position.y + line.c) / (pow(line.a, 2) + pow(line.b, 2));
	if (0) {//(dot >= 0 && d >= 2.0) {
		target.x = data.position.x - k*line.a;
	}
	// 内積が負、もしくはほぼ目標の直線上にいる時
	else {
		// 敵の正面を目標点に
		double d_shoot = muDistance(ps, data.myGoal.position);  // シュート距離
		double angle_shoot = muAngle(data.myGoal.position, ps); // シュートの角度（ゴール中心-対象の直線の角度）

		// ラインまでの距離に応じてrを変化させる（なかなかアプローチしてくれないため）
		double r_d = r / (1 + d);
		target.x = (d_shoot - r_d)*cos(angle_shoot) + data.myGoal.position.x;
	}
	// DF（後衛）が前に行き過ぎないように制限
	if (data.role == Role::Gamma || data.role == Role::Delta) {
		if (target.x > DEFENCE_LIMIT_X) target.x = DEFENCE_LIMIT_X;
	}
	// y, 角度の計算は共通
	target.y = -(line.a / line.b)*target.x - (line.c / line.b);
	target.angle = muAngle(data.position, data.ball.position);

	return target;
}


// --------------------------------------------------------------------------
// Behavior::BlockPassline(データ, パサーの位置データ, レシーバの位置データ、手前何ｍに位置するか)
// 敵のパスラインをブロックする移動地点を算出
// 戻り値 位置データ
// --------------------------------------------------------------------------
Position Behavior::BlockPassline(Data &data, Position pp, Position pr, double r) {
	/*/
	if (data.color == 0) {
	switch(data.role) {
	case Role::Beta:
	printf("Betaは(%.2f, %.2f)のパスを守るぞ\n", pr.x, pr.y);
	break;
	case Role::Gamma:
	printf("Gammaは(%.2f, %.2f)のパスを守るぞ\n", pr.x, pr.y);
	break;
	case Role::Delta:
	printf("Deltaは(%.2f, %.2f)のパスを守るぞ\n", pr.x, pr.y);
	break;
	default:
	break;
	}
	}//*/

	// 目標点
	Position target;

	// 直線パラメータの取得
	LineParameter line = getLineParameter(pp, pr);

	// 内積の計算
	double dot = getDotFromPoint(pr, pp, pr, data.position);
	// 直線までの距離の計算
	double d = getDistanceToLine(data.position, line);

	double k = (line.a*data.position.x + line.b*data.position.y + line.c) / (pow(line.a, 2) + pow(line.b, 2));
	if (1) {//(dot >= 0 && d >= 0.5) {
		target.x = data.position.x - k*line.a;
	}
	// 内積が負、もしくはほぼ目標の直線上にいる時
	else {
		// 敵の正面を目標点に
		double d_pass = muDistance(pp, pr);  // パス距離
		//double r = 1.0; //d_pass / 2.0; // レシーバの何ｍ手前に位置するか
		double angle_pass = muAngle(pr, pp); // パスの角度（ボール位置-対象の直線の角度）

		target.x = r*cos(angle_pass) + pr.x;
	}
	// DF（後衛）が前に行き過ぎないように制限
	if (data.role == Role::Gamma || data.role == Role::Delta) {
		if (target.x > DEFENCE_LIMIT_X) target.x = DEFENCE_LIMIT_X;
	}
	// y, 角度の計算は共通
	target.y = -(line.a / line.b)*target.x - (line.c / line.b);
	target.angle = muAngle(data.position, data.ball.position);

	return target;
}



// --------------------------------------------------------------------------
// FindOppNearestBall(データ)
// 最もボールに近い敵の検出
// 戻り値 敵の障害物番号
// --------------------------------------------------------------------------
int FindOppNearestBall(Data &data){
	int HaveBallNum = -1;
	float d_min = 100.0;
	for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
		if (data.obstacles[j].distance > 0.0 && !data.obstacles[j].teammate) {
			float d = muDistance(data.obstacles[j].position, data.ball.position);
			if (d >= 0.0) {
				if (d < d_min){
					d_min = d;
					HaveBallNum = j;
				}
			}
		}
	}
	return HaveBallNum;
}


// --------------------------------------------------------------------------
// FindOppHaveBall(データ)
// ボールを持つ（ボールに近い）敵の検出
// 戻り値 ボールを持つ敵の障害物番号
// --------------------------------------------------------------------------
int FindOppHaveBall(Data &data){
	int HaveBallNum = 999;
	float HaveBallThreshold = 0.5; // 敵とボールの距離の閾値
	float d_min = HaveBallThreshold;
	for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
		if (data.obstacles[j].distance > 0.0 && !data.obstacles[j].teammate) {
			float d = muDistance(data.obstacles[j].position, data.ball.position);
			if (d <= HaveBallThreshold){
				if (HaveBallNum != 999){
					if (d < d_min){
						d_min = d;
						HaveBallNum = j;
					}
				}
				else{
					d_min = d;
					HaveBallNum = j;
				}
			}
		}
	}
	return HaveBallNum;
}

// --------------------------------------------------------------------------
// Behaivior::getBlockDistance(データ、シューターの位置)
// シュートブロック時の敵との間隔を計算
// 戻り値 ブロックであける距離
// --------------------------------------------------------------------------
double Behavior::getBlockDistance(Data &data, Position ps) {
	// L1:ループ高さから算出した距離　L2:ゴール両端角から算出した距離
	double L1 = BLOCK_DISTANCE_DEF, L2 = BLOCK_DISTANCE_DEF;

	// シュート角度の算出
	double angle = angle_shoot;
	// 距離に応じて角度を変える(シュート初速10[m/s]用)
#if 1
	double shoot_d = muDistance(ps, data.myGoal.position);
	double shoot_angle = 20.0 * DEG_TO_RAD;
	if (shoot_d > 4.5 && shoot_d < 9.2) angle = 0.0153 * pow(shoot_d, 2) - 0.1445*shoot_d + 0.7883; // vel = 10.0 
	else angle = 45.0 * DEG_TO_RAD;
	printf("[%d] angle = %f\n\n", data.id, angle*RAD_TO_DEG);
#endif

	double h_max = 0.5 * (pow(v_shoot*sin(angle), 2)) / gravity;
	if (h_max >= height_robot) L1 = (v_shoot*cos(angle) / gravity) * ((v_shoot*sin(angle) - sqrt(pow(v_shoot*sin(angle), 2) - 2 * gravity*height_robot))) + width_robot / 2.0 + width_opp / 2.0 - 0.135;

	Position goalpost1 = data.myGoal.position, goalpost2 = data.myGoal.position;
	goalpost1.y += GOAL_WIDTH / 2.0; goalpost2.y -= GOAL_WIDTH / 2.0;
	double theta = getAngleFromPoint(ps, goalpost1, ps, goalpost2);
	if (theta <= M_PI) L2 = width_robot / 2.0 / tan(theta / 2.0);
	//printf("[%d] L1 = %.2f, L2 = %.2f\n\n", data.id, L1, L2);
#if 1
	if (L1 < L2) return L1 - BLOCK_OFFSET;
	else return L2 - BLOCK_OFFSET;
#else
	return L1;
#endif
}



// --------------------------------------------------------------------------
// Behaivior::getAttackTime(データ，敵, 味方)
// 敵の攻撃にかかる時間を計算
// 戻り値 シュートを打つまでにかかる時間
// --------------------------------------------------------------------------
double Behavior::getAttackTime(Data &data, Opponent opp){
	// パス時間　移動時間　回転に要する時間　シュート時間
	double t_pass = 0.0, t_move = 0.0, t_deflect = 0.0, t_shoot = 0.0;

	// t_pass
	if (!opp.haveball) t_pass = muDistance(opp.position, data.ball.position) / v_pass;
	//printf("j : [%d] t_pass = %.2f ", j, t_pass);

	// t_move
	if (opp.priority) t_move = muDistance(opp.position, opp.second_position) / v_opp;
	//printf("t_move = %.2f ", t_move);

	// t_deflect
	if (!opp.priority) {
		double angle_def = getAngleFromPoint(opp.position, data.myGoal.position, opp.position, data.ball.position);
		t_deflect = angle_def / angular_opp;
	}
	//printf("t_deflect = %.2f ", t_deflect);

	// t_shoot
	//if (opp.priority) t_shoot = muDistance(opp.second_position, data.myGoal.position) / v_shoot;
	//else t_shoot = muDistance(opp.position, data.myGoal.position) / v_shoot;

	double tsum = t_pass + t_move + t_deflect + t_shoot;
	return tsum;
}

// --------------------------------------------------------------------------
// Behaivior::getShootThreat(データ，敵, ボールを持つ敵)
// 敵の位置からシュート脅威度を計算
// 戻り値 評価値
// --------------------------------------------------------------------------
double Behavior::getShootThreat(Data &data, Position opp, Position opp_first){
	// 重み（重みを下げると依存度が下がる）
	double a_d = 1.0; // 距離の重み
	double a_ang = 1.0; // 角度の重み 
	double a_x = 1.0; // x座標重み
	Position pc; // どこからの距離、角度を測るか
	pc.x = -9.0; pc.y = 0.0;
	//double l_x = -6.75; // どこを最も危ないxラインにするか
	double l_x = opp_first.x; // どこを最も危ないxラインにするか

	double e = 0.0;
	double d = muDistance(pc, opp);
	double ang = getAngleFromPoint(opp, pc, data.center.position, pc);
	//double x_tmp = fabs(l_x - opp.x);
	double x_tmp = opp.x - l_x;
	//e = 1.0/(1+exp(a_d*d)) + 1.0/(1+exp(a_ang*ang)) + 1.0/(1+exp(a_x*x_tmp));
	e = 1.0 / (1 + exp(a_d*d)) + 1.0 / (1 + exp(a_ang*ang));
	//e = e / 2.0;
	return e;
}

// --------------------------------------------------------------------------
// Behaivior::getShootContribution(データ, 敵，味方の位置)
// 敵との位置関係から味方のシュートブロック貢献度を計算
// 戻り値 評価値
// --------------------------------------------------------------------------
double Behavior::getShootContribution(Data &data, Opponent opp, Position p_mate) {
	// 重み（重みを下げると依存度が下がる）
	double a_d = 1.0; // 距離の重み
	double a_ang = 1.0; // 角度の重み 

	const double d_offset = 0.5; // 敵の手前オフセット
	Position d1_p;
	double dis_tmp = muDistance(data.myGoal.position, opp.position) - d_offset;
	double theta_tmp = muAngle(data.myGoal.position, opp.position);
	d1_p.x = dis_tmp * cos(theta_tmp) + data.myGoal.position.x;
	d1_p.y = dis_tmp * sin(theta_tmp) + data.myGoal.position.y;
	printf("d1_p = (%.2f, %.2f)\n\n", d1_p.x, d1_p.y);

	double e = 0.0;
	//double d1 = muDistance(opp.position, p_mate);
	double d1 = muDistance(d1_p, p_mate);
	double d2 = muDistance(opp.shootblock, p_mate);
	double d3 = muDistance(opp.position, opp.shootblock);
	//double d = d1+d2-d3;
	double d = d1;
	//double d = d2;
	double ang1 = getAngleFromPoint(opp.position, p_mate, opp.position, data.myGoal.position); // シュートラインとの角度差
	double ang2 = getAngleFromPoint(opp.shootblock, p_mate, opp.shootblock, data.myGoal.position);
	double ang = ang1;
	//if (data.role == Role::Gamma) printf("angle = %.2f\n\n", fai * RAD_TO_DEG);
	if (d2 <= 0.35) e = 1.0; // ある程度近ければ１にする
	else e = 1.0 / (1 + exp(a_d*d)) + 1.0 / (1 + exp(a_ang*ang));
	return e;
}

// --------------------------------------------------------------------------
// Behaivior::getPassContribution(データ, 敵，味方の位置)
// 敵との位置関係から味方のパスブロック貢献度を計算
// 戻り値 評価値
// --------------------------------------------------------------------------
double Behavior::getPassContribution(Data &data, Opponent opp, Position p_mate) {
	// 重み（重みを下げると依存度が下がる）
	double a_d = 1.0; // 距離の重み
	double a_ang = 1.0; // 角度の重み 

	double e = 0.0;
	double d_pass = muDistance(opp.position, data.ball.position);
	double d1 = muDistance(p_mate, opp.position);
	double d2 = muDistance(p_mate, data.ball.position);
	double d = (d1 + d2) - d_pass;
	double ang = getAngleFromPoint(opp.shootblock, p_mate, data.ball.position, p_mate);
	ang = M_PI - ang;
	//if (data.role == Role::Gamma) printf("angle = %.2f\n\n", fai * RAD_TO_DEG);
	e = 1.0 / (1 + exp(a_d*d)) + 1.0 / (1 + exp(a_ang*ang));
	//if (opp.priority == 1) e = 0.0;
	return e;
}


// --------------------------------------------------------------------------
// Behaivior::getLineParameter(始点, 終点)
// 2点から直線の式(ax + by + c = 0)のパラメータを導出
// 戻り値 直線パラメータ（a, b, c）
// --------------------------------------------------------------------------
LineParameter Behavior::getLineParameter(Position p0, Position p1) {
	LineParameter line;
	line.a = (p1.y - p0.y) / (p1.x - p0.x);
	line.b = -1.0;
	line.c = -line.a*p0.x + p0.y;

	return line;
}

// --------------------------------------------------------------------------
// Behaivior::getDotFromPoint(第1ベクトル始点, 第1ベクトル終点, 第2ベクトル始点, 第2ベクトル終点)
// 4点からベクトルの内積を計算
// 戻り値 内積の値
// --------------------------------------------------------------------------
double Behavior::getDotFromPoint(Position a1, Position a2, Position b1, Position b2) {
	return (a2.x - a1.x)*(b2.x - b1.x) + (a2.y - a1.y)*(b2.y - b1.y);
}

// --------------------------------------------------------------------------
// Behaivior::getAngleFromPoint(第1ベクトル始点, 第1ベクトル終点, 第2ベクトル始点, 第2ベクトル終点)
// 4点から2直線間の角度を算出
// 角度[rad] 
// --------------------------------------------------------------------------
double Behavior::getAngleFromPoint(Position a1, Position a2, Position b1, Position b2) {
	double angle = 0.0;
	double dot = getDotFromPoint(a1, a2, b1, b2);
	double d1 = muDistance(a1, a2);
	double d2 = muDistance(b1, b2);
	if (d1 * d2 >= 0.0) {
		double tmp = dot / (d1*d2);
		if (tmp > 1.0) tmp = 1.0;
		angle = acos(tmp);
	}
	return angle;
}

// --------------------------------------------------------------------------
// Behaivior::getDistanceToLine(位置データ, 直線パラメータ)
// ある位置から直線までの移動距離を計算
// 戻り値 直線までの垂線の長さ
// --------------------------------------------------------------------------
double Behavior::getDistanceToLine(Position p0, LineParameter line) {
	return fabs(line.a*p0.x + line.b*p0.y + line.c) / (sqrt(pow(line.a, 2) + pow(line.b, 2)));
}





// --------------------------------------------------------------------------
// Behavior::gotoDFhomePos(データ)
// インプレイ時のDFホームポジションへ移動
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::gotoDFHomePos(Data &data) {
	// 仲間の数を数える（Goalie, NBU除く）
	int num = 0;
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].role != Role::Goalie && data.teammates[i].id != 6 && data.teammates[i].available) num++;
	}

	// DFテスト（シミュレータ用）
#ifdef DF_TEST_NUM
	num = DF_TEST_NUM;
#endif

	Position target;
	// みんないるとき
	if (num >= 3) {
		// MF(ベータ）
		if (data.role == Role::Beta) {
			target.x = 0.0; //BETA_DEFENCE_X;
			target.y = 0.0; //BETA_DEFENCE_Y;
		}
		// 後衛（ガンマ、デルタ）
		else if (data.role == Role::Gamma || data.role == Role::Delta) {
			for (int i = 0; i < MAX_ROBOT_NUM; i++) {
				if (data.teammates[i].available) {
					// もう片方の後衛のいない方のサイドに移動
					if (data.teammates[i].role == Role::Gamma || data.teammates[i].role == Role::Delta) {
						if (data.position.y > data.teammates[i].position.y) {
							target.x = GAMMA_DEFENCE_X; //-4.5;
							target.y = GAMMA_DEFENCE_Y; //3.0;
							break;
						}
						else {
							target.x = DELTA_DEFENCE_X; //-4.5;
							target.y = DELTA_DEFENCE_Y; //-3.0;
							break;
						}
					}
				}
			}
		}
	}
	// デルタがいない
	else {
		if (data.role == Role::Beta) {
			target.x = -2.5; //BETA_DEFENCE_X;
			target.y = 0.0; //BETA_DEFENCE_Y;
		}
		else if (data.role == Role::Gamma || data.role == Role::Delta) {
			target.x = -5.0;
			target.y = 0.0;
		}
	}

	// 回避フラグ
	int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;
	//int flag = MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;

	// 移動
	data.O_state = OffenceState::defence_func_gotoDFHomePos;
	moveto(data, target, flag);
}



// --------------------------------------------------------------------------
// Behaivior::getCoverPos(データ、ボールを持つ敵、ボールを持たない敵)
// カバー位置算出
// 戻り値 位置データ
// --------------------------------------------------------------------------
Position Behavior::getCoverPos(Data &data, Opponent opp_first, Opponent opp_second) {
	Position Cover;
	Position d_cover, s_cover;

	// s_coverのとり方
	Position s_cover_pos = opp_second.shootblock;
#if 1
	// ボールがどっち向いてるかで押し上げるか決める
	Opponent ballhandler;
	double dis_ball_min = 10.0;
	for (int j = 0; j < data.myarea_opp_num; j++) {
		double dis_ball = muDistance(data.opponents[j].position, data.ball.position);
		if (dis_ball_min > dis_ball) {
			dis_ball_min = dis_ball;
			ballhandler = data.opponents[j];
		}
	}
	double angle_pass = getAngleFromPoint(ballhandler.position, data.ball.position, ballhandler.position, opp_second.position);
	if (angle_pass < 15.0 * DEG_TO_RAD) {
		s_cover_pos = opp_second.position;
		// 敵とぶつからないようにちょっと調整
#if 1
		double offset_tmp = 0.5;
		double angle_tmp = muAngle(opp_second.position, opp_first.shootblock);
		s_cover_pos.x += offset_tmp * cos(angle_tmp);
		s_cover_pos.y += offset_tmp * sin(angle_tmp);
#endif
	}
#endif
	//s_cover_pos = opp_second.position;

	// リミット
	double angle_limit = 60.0 * DEG_TO_RAD; // 味方となす角度の上限
	double d_limit_min = 1.0; // 味方との距離の下限
	double angle_cover = angle_limit;
	// d_cover, s_coverのなす角
	double ang_s = getAngleFromPoint(opp_first.shootblock, data.myGoal.position, opp_first.shootblock, s_cover_pos);
	if (ang_s < angle_limit) angle_cover = ang_s;
	if (opp_second.position.y > opp_first.position.y) angle_cover *= -1.0;

	// ドリブルカバー位置
	double x = -d_limit_min;
	double y = 0.0;
	double angle = angle_cover + muAngle(data.myGoal.position, opp_first.shootblock);
	d_cover.x = opp_first.shootblock.x + x * cos(angle) - y * sin(angle);
	d_cover.y = opp_first.shootblock.y + x * sin(angle) + y * cos(angle);

	// opp_secondのシュートライン上にs_coverを設定
	//printf("[%d] ops = (%f, %f)\nopshoot = (%f, %f)\n\n", data.id, opp_second.position.x, opp_second.position.y, opp_second.shootblock.x, opp_second.shootblock.y);
	LineParameter sline = getLineParameter(s_cover_pos, data.myGoal.position);
	LineParameter dline = getLineParameter(opp_first.shootblock, d_cover);
	double k1 = -dline.a / dline.b + sline.a / sline.b;
	double k2 = dline.c / dline.b - sline.c / sline.b;
	s_cover.x = k2 / k1;
	s_cover.y = -(dline.a * s_cover.x + dline.c) / dline.b;

	// s_cover, d_coverを結んだ線上に目標点を取る

#if 1
	// 脅威度、貢献度を見てどっちによるか重みをつける
	double w_f = 1.0, w_s = 1.0;
	double th_f = 1.0, con_f = 0.0, th_s = 1.0, con_s = 0.0;

#if 1//OPP_SHOOT_THREAT
	th_f = getShootThreat(data, opp_first.position, opp_first.position);
	th_s = getShootThreat(data, opp_second.position, opp_first.position);
#endif

#if 0//CON_MATE
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie && data.teammates[i].id != 6) {
			con_f += getShootContribution(data, opp_first, data.teammates[i].position);// + getPassContribution(data, opp_first, data.teammates[i].position);
			con_s += getShootContribution(data, opp_second, data.teammates[i].position) + getPassContribution(data, opp_second, data.teammates[i].position);
		}
	}
	printf("[%d] con_f = %f       con_s = %f\n\n", data.id, con_f, con_s);
#endif
	w_f = th_f * (1 - con_f);
	w_s = th_s * (1 - con_s);

	Cover.x = (w_f*d_cover.x + w_s*s_cover.x) / (w_f + w_s);
	Cover.y = (w_f*d_cover.y + w_s*s_cover.y) / (w_f + w_s);
#else
	// d_coverとopp_second.shootblockまでの距離が同じになるようにカバー位置をとる
	double d_tri = muDistance(d_cover, opp_second.shootblock);
	double ang_tri = getAngleFromPoint(d_cover, s_cover, d_cover, opp_second.shootblock);
	double length = 0.0;
	if (muDistance(d_cover, s_cover) > muDistance(s_cover, opp_second.shootblock)) {
		length = (d_tri / 2.0) / cos(ang_tri);
	}
	else length = muDistance(d_cover, s_cover);

	double theta_line = muAngle(opp_first.shootblock, d_cover);
	Cover.x = length*cos(theta_line) + d_cover.x;
	Cover.y = length*sin(theta_line) + d_cover.y;
#endif

	// シュートラインまでの距離が2mくらいの地点を上限にする
#if 1
	double length_limit = cover_distoline / sin(ang_s);
	if (muDistance(opp_first.shootblock, Cover) > length_limit) {
		double angle_tmp = muAngle(opp_first.shootblock, s_cover);
		Cover.x = length_limit*cos(angle_tmp) + opp_first.shootblock.x;
		Cover.y = length_limit*sin(angle_tmp) + opp_first.shootblock.y;
	}
#endif

	return Cover;
}




// --------------------------------------------------------------------------
// Behaivior::getDribbleCover(データ、味方DF、味方DFがマークする敵)
// 敵が1台の時のドリブル突破のカバー位置算出
// 戻り値 位置データ
// --------------------------------------------------------------------------
Position Behavior::getDribbleCover(Data &data, Opponent opp_first, Opponent opp_second) {
	double l = cover_dis / 2.0; //2.5;
	double theta = cover_angle / 2.0;
	//    theta = getAngleFromPoint(opp_first.shootblock, data.myGoal.position, opp_first.shootblock, opp_second.shootblock);
	if (opp_first.position.y < 0.0) theta *= -1.0;

	Position d_cover;
	double x = -l;
	double y = 0.0;
	double angle = theta + muAngle(data.myGoal.position, opp_first.shootblock);
	d_cover.x = opp_first.shootblock.x + x * cos(angle) - y * sin(angle);
	d_cover.y = opp_first.shootblock.y + x * sin(angle) + y * cos(angle);

	//printf("opp_first:(%.2f, %.2f)  opp_first.shootlock(%.2f, %.2f)\nd_cover:(%.2f, %.2f)\n\n", opp_first.position.x, opp_first.position.y, opp_first.shootblock.x, opp_first.shootblock.y, d_cover.x, d_cover.y);

	return d_cover;
}


// --------------------------------------------------------------------------
// Behaivior::getPassCover(データ、パサー、レシーバ)
// パスカバー位置算出
// 戻り値 位置データ
// --------------------------------------------------------------------------
Position Behavior::getPassCover(Data &data, Opponent opp_first, Opponent opp_second, Position Cover) {
	// パスカットを狙えつつ、できなくてもプレッシャーをかけれる位置

	double r = 2.0;  // パスレシーバの手前何メートルに行くか

	Position p_cover;
	//p_cover = BlockPassline(data, opp_first.position, opp_second.position, r);
	p_cover = BlockPassline(data, data.ball.position, opp_second.position, 1.0);//muDistance(data.ball.position, opp_second.position));
	//double x = -r;
	//double y = 0.0;
	//double angle = muAngle(data.ball.position, opp_second.position);
	//p_cover.x = opp_second.position.x + x * cos(angle) - y * sin(angle);
	//p_cover.y = opp_second.position.y + x * sin(angle) + y * cos(angle);
	printf("[%d] P_cover(%.2f, %.2f)\n\n", data.id, p_cover.x, p_cover.y);
	return p_cover;
}


// --------------------------------------------------------------------------
// Behaivior::getSpaceCover(データ、マークする敵)
// 裏スペースのカバー位置算出
// 戻り値 位置データ
// --------------------------------------------------------------------------
Position Behavior::getSpaceCover(Data &data, Teammate buddy, Opponent opp_first, Opponent opp_second){
	// マークする敵のシュートライン上に点をとる(ドリブルカバーの延長線上)
	Position d_cover = getDribbleCover(data, opp_first, opp_second);

	Position s_cover;
	double cover_angle = getAngleFromPoint(buddy.position, data.myGoal.position, buddy.position, d_cover);
	if (getAngleFromPoint(buddy.position, data.myGoal.position, buddy.position, opp_second.shootblock) < cover_angle) {
		s_cover = opp_second.shootblock;
		
	}
	else {
		
		LineParameter d_cover_line, s_cover_line;
		d_cover_line = getLineParameter(buddy.position, d_cover);
		s_cover_line = getLineParameter(opp_second.position, data.myGoal.position);

		double k1 = -d_cover_line.a / d_cover_line.b + s_cover_line.a / s_cover_line.b;
		double k2 = d_cover_line.c / d_cover_line.b - s_cover_line.c / s_cover_line.b;
		s_cover.x = k2 / k1;
		s_cover.y = -(d_cover_line.a * s_cover.x + d_cover_line.c) / d_cover_line.b;
	}
	return s_cover;
}


// --------------------------------------------------------------------------
// Behaivior::checkPassCut(データ、通常カバー位置、パスカバー位置)
// カバーリングする位置からパスカット可能か判断
// 戻り値 0 : パスカット不可　　1 : パスカット可能
// --------------------------------------------------------------------------
int Behavior::checkPassCut(Data &data, Position cover, Position p_cover){
	// ボールからパスカバー位置までの距離
	double d_pass = muDistance(data.ball.position, p_cover);
	double t_pass = d_pass / v_pass;

	// 自身の現在のパスライン方向の速度を考慮
	double v0_passline = 0.0;
	if (fabs(data.speed.norm) >= 0.2) {
		double theta = muAngle(data.position, p_cover, data.speed.theta); // 現在の速度ベクトルとの角度差
		double v0_passline = (data.speed.norm * cos(theta));
		//if (data.role == Role::Gamma) printf("sumAngle : %.2f v_passline : %.2f\n", (theta + data.speed.theta)*RAD_TO_DEG, v_passline);
		//v_passline_x = v_passline * cos(theta + data.speed.theta);
		//v_passline_y = v_passline * sin(theta + data.speed.theta);
	}
	double d = v0_passline * t_pass + 0.5 * MAX_LINEAR_ACC * pow(t_pass, 2); // ロボットの現在速度も考慮

	// t_pass間に自分が動ける距離
	//double d = MAX_VELOCITY * t_pass;

	// 自分からp_coverまでの距離
	double d_line = muDistance(data.position, p_cover) - 0.2;
	printf("t_pass : %.2f   d_line : %.2f   d : %.2f\n\n", t_pass, d_line, d);
	if (d / d_line >= 0.95) return 1;
	else return 0;
}

// --------------------------------------------------------------------------
// Behaivior::checkOpponentPass(データ、パサー、パスレシーバ)
// ドリブル突破のカバー位置算出
// 戻り値 0 : パス来てない    1 : パス来てる
// --------------------------------------------------------------------------
int Behavior::checkOpponentPass(Data &data, Opponent opp_first, Opponent opp_second){
	// ボールの速度ベクトルからこっちにボールが向かってるか判断
	double ball_speed = data.ball.speed.norm;
	double ball_theta = data.ball.speed.theta;
	if (opp_first.haveball) return 0;
	else {
		if (ball_speed > 2.0 && fabs(muAngle(data.ball.position, opp_second.position) - ball_theta) < 5.0 * DEG_TO_RAD) return 1;
		else return 0;
	}
}
