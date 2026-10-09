#include ".\inplay.h"
#include "..\behavior.h"

// --------------------------------------------------------------------------
// Behavior::support(データ)
// MF(ミッドフィールダー)の行動
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::support(Data &data)
{
	int num = 0;

	data.state = State::Init;

	// プレイヤーを数える
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) num++;
	}

	// Alphaの情報
	Teammate alpha = Teammate();
	Teammate beta = Teammate();
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].available && data.teammates[i].role == Role::Alpha) alpha = data.teammates[i];
		if (data.teammates[i].available && data.teammates[i].role == Role::Beta) beta = data.teammates[i];
	}

	if ((alpha.ball.distance > 2.0 || beta.ball.distance > 2.0) && alpha.state != State::InPlay::PassFinish && data.role == Role::Gamma && data.ball.position.x > 1.0) {
		defence(data);
		return;
	}

	// ボールが見えない
	if (data.ball.distance < 0.0) {
#if INPLAY_PASS
		// passのときは見えていなくてもカバーする
		cover_for_pass(data);
#else
		// パスしない時は今までどおり
		// 目標位置を計算
		Position target;
		target.x = BETA_DEFENCE_X;
		target.y = 0.0;

		// 回避フラグ
		int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

		// 移動
		moveto(data, target, flag);
#endif
	}
	// ボール見えた
	else {
		// ボールを持っている
		if (data.haveBall == 1) {
			dribble(data);
		}
		else {
			// 自分とボール位置の角度
			double ball_angle = muAngle(data.position, data.ball.position);

			// 仲間がボールに近い
			if (checkTeamNearBall(data, 5.0, 2.0)) {
				// ボールが近い
				if (data.ball.distance < 1.0) {
					// ボール回避
					move(1.5, data.ball.angle + M_PI, 0.0);
				}
				// ボールが遠い
				else {
					// passの時はbetaが優先してボールゲットする
#if INPLAY_PASS
					int get = 1;
					int team = 0;
					for (int i = 0; i < MAX_ROBOT_NUM; i++) {
						// no robot without alpha
						if (data.teammates[i].available && data.teammates[i].role != Role::Alpha) {
							// allive robot
							team = 1;
						}
					}
					if (team == 1) {
						for (int i = 0; i < MAX_ROBOT_NUM; i++) {
							if (data.teammates[i].available && data.teammates[i].role != Role::Alpha) {
								// alpha以外のロボットが自分よりも近い時はgetしない
								if (data.ball.distance > data.teammates[i].ball.distance) {
									get = 0;
								}
							}
						}
					}
					else			get = 1;
					// 近い時はballget
					//alphaのボールまでの距離が1.5m以上で自分が二番目にボールに近い
					if (alpha.ball.distance > 1.5 && get == 1)	ballGet(data);
					else if (alpha.state == State::InPlay::PassFinish && get == 1 && !alpha.haveBall) {
						ballGet(data);
					}
					else {
						cover_for_pass(data);
					}
#else
				// パスしない時は今までどおり
				// カバーに入る
					if (alpha.position.x > PASS_OFFSET) cover(data);
					else {
						if (data.ball.position.x > 0.0) ballGet(data);
						else                            cover(data);
					}
#endif
				}
			}
			// 仲間がボールから遠い
			else {
				// ボール速度の相対角度
				double ball_speed_angle = fabs(data.position.angle - data.ball.speed.theta);
				// ボールが自分に向かってきている時、sway
				// ボールの速度が0.8m/s以上の時（止まっているor遅い時は自分からボールゲットする）
				if (ball_speed_angle > 140 * DEG_TO_RAD && ball_speed_angle < 220 * DEG_TO_RAD && data.ball.speed.norm > 0.8) {
					// PD制御
					const double P = 40.0, D = 5.0;
					//double last = 0.0;//上の初期化に入れた
					double sub_get = 0.0;
					static double sway_get;
					static double ball_last_get = fabs(data.ball.angle);
					sub_get = fabs(data.ball.angle);
					sway_get = (P * sub_get) + (D * (sub_get - ball_last_get));
					ball_last_get = sub_get;

					move(sway_get, (data.ball.angle > 0.0) ? M_PI / 2.0 : -M_PI / 2.0, data.ball.angle);
					return;
				}

				//ボールゲットのための角速度制限ON
				data.ballget = 1;
				ballGet(data);
			}
		}
	}
}

// --------------------------------------------------------------------------
// Behavior::cover(データ)
// カバー
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::cover(Data &data)
{
	const double t = 0.1;

	// 基本位置
	Position target;

	// ボール位置
	Position ball;
	ball.x = data.ball.position.x + t * data.ball.speed.x;
	ball.y = data.ball.position.y + t * data.ball.speed.y;
	ball.angle = muAngle(data.position, ball);

	// ボールが自ペナルティエリア近く
	if (data.ball.position.x > -7.0 && data.ball.position.x < -5.0 && fabs(data.ball.position.y) < 3.0) {
		// ボールの横(近い方を選ぶ
		Position target1, target2;
		target1.x = ball.x - 0.0;
		target1.y = ball.y - 2.0;
		target1.angle = muAngle(data.position, data.ball.position);
		target2.x = ball.x - 0.0;
		target2.y = ball.y + 2.0;
		target2.angle = muAngle(data.position, data.ball.position);

		// 目標位置までの距離
		double dist1 = muDistance(data.position, target1);
		double dist2 = muDistance(data.position, target2);

		// 近いほうに移動
		if (dist1 < dist2) target = target1;
		else               target = target2;
	}
	// デフォルト
	else {
		// 目標位置を計算
		double x = 3.0;
		double y = 0.0;
		double angle = muAngle(data.myGoal.position, data.ball.position);
		target.x = ball.x + x * cos(angle) - y * sin(angle);
		target.y = ball.y + x * sin(angle) + y * cos(angle);
		target.angle = muAngle(data.position, data.ball.position);
	}

	// 回避フラグ
	int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_BALL | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

	// 目標位置へ移動
	moveto(data, target, flag);
}

// --------------------------------------------------------------------------
// Behavior::cover_for_pass(データ)
// カバー
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::cover_for_pass(Data &data)
{
	const double t = 0.1;

	// 基本位置
	Position target;

	// ボール位置
	Position ball;
	ball.x = data.ball.position.x + t * data.ball.speed.x;
	ball.y = data.ball.position.y + t * data.ball.speed.y;
	ball.angle = muAngle(data.position, ball);
	// ゴール角度
	double goalAngle = muAngle(data.position, data.goal.position);
	// 目標角度
	target.angle = goalAngle;

	// Alphaの情報
	Teammate alpha;
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].available && data.teammates[i].role == Role::Alpha) alpha = data.teammates[i];
	}

	// alphaが生きている時にサポートする
	if (alpha.available || data.role == Role::Alpha) {
		// pass mapで算出されたレシーブポイントへ移動
		if (data.role == Role::Beta || data.role == Role::Alpha) {
			target.x = data.pass_loc_beta_x;
			target.y = data.pass_loc_beta_y;
		}
		else if (data.role == Role::Gamma) {
			target.x = data.pass_loc_gamma_x;
			target.y = data.pass_loc_gamma_y;
		}
		else {
			target.x = data.pass_loc_beta_x;
			target.y = data.pass_loc_beta_y;
		}

		//printf("data.pass_loc_x %f data.pass_loc_y %f\n",data.pass_loc_x, data.pass_loc_y);
		// 目的地のx方向に辿り着いた時、アルファの方を向く(ゴールに近い時)
		if (data.role == Role::Beta || data.role == Role::Gamma) {
			//if (fabs(data.position.x - target.x) < 1.5){
			//	//target.angle = muAngle(data.position, alpha.position);
			//	//// 位置計算
			//	//if (data.role == Role::Beta){
			//	//	double pos_x = alpha.position.x + (beta_area)* cos(alpha.position.angle);
			//	//	double pos_y = alpha.position.y + (beta_area)* sin(alpha.position.angle);
			//	//	target.angle = muAngle(data.position.x, data.position.y, pos_x, pos_y);
			//	//}
			//	//else if (data.role == Role::Gamma){
			//	//	double pos_x = alpha.position.x + (gamma_area)* cos(alpha.position.angle);
			//	//	double pos_y = alpha.position.y + (gamma_area)* sin(alpha.position.angle);
			//	//	target.angle = muAngle(data.position.x, data.position.y, pos_x, pos_y);
			//	//}
			//	//if (fabs(muAngle(alpha.position, data.position, alpha.position.angle)) < 40 * DEG_TO_RAD){
			//		//target.angle = muAngle(data.position, alpha.position);
			//	//}
			//	data.state = State::InPlay::SetReceive;
			//}
			target.angle = muAngle(data.position, alpha.position);
			data.state = State::InPlay::SetReceive;
		}
	}
	// デフォルト(alphaが死んでいる時)
	else {
		//// 目標位置を計算
		double x = -2.0;
		double y = 0.0;

		//自分のゴールに背を向けてボールへ向かう
		double angle = muAngle(data.myGoal.position, data.ball.position);
		target.x = ball.x + x * cos(angle) - y * sin(angle);
		target.y = ball.y + x * sin(angle) + y * cos(angle);
		target.angle = muAngle(data.position, data.ball.position);
	}

	// X座標制限
	if (target.x < -FIELD_HEIGHT / 2.0) target.x = -FIELD_HEIGHT / 2.0;

	// 回避フラグ
	int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;


	// 目標位置へ移動
	moveto(data, target, flag);
}