#include "./setplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::runMyPenaltyKick(データ)
// ペナルティキック
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runMyPenaltyKick(Data &data)
{
	static int state = 0;       // 状態
	static int direction = 0;   // キック方向（0:左 1:右）
	static double loss, last;
	static int ALPHA;

	// 初期化
	if (data.state == State::Init) {
		state = 0;
		loss = 0.0;
		last = muGetTickCount();
		data.state = State::SetPlay::NotReady;
		runStart = posStart = muGetTickCount();
		direction = rand() % 2;
		ALPHA = data.team_nearestball_role;
	}
	// 実行中
	else {
		// 時間経過を測る
		double now = muGetTickCount() - runStart;

		// 制限時間内
		if (now < SETPLAY_TIME_INFINITE) {
			// ポジショニングできていない
			if (data.state == State::SetPlay::NotReady) {
				posMyPenaltyKick(data);
				loss = now;
			}
			// ポジショニングできた
			else {
				now -= loss;
				data.hardware.variablekicker.height = KICKER_HIGH;
				// Alphaさん
				if (data.role == ALPHA) {
					// ボールが見える
					if (data.ball.distance > 0.0) {
						// Step1: 相手ゴールへ向かう
						if (state == 0) {
							double x = data.ball.position.x + ALPHA_MY_PK_X;
							double y = data.ball.position.y + ALPHA_MY_PK_Y;
							double r = muAngle(data.position, data.ball.position);

							// 目的地に着いたら次へ
							if (moveto(data, x, y, r)) {
								last = now;
								state++;
							}
						}
						// Step2: 蹴る方向に回る
						else if (state == 1){
							// ボールを持ったら次へ
							if (data.haveBall == 0) {
								// ボールに向かって前進
								move(0.4, 0, data.ball.angle);
								printf("state=%d\n", state);
								// パス
							}
							else{
								//ポジショニング位置
								Position penalty_minus(9.0, -1.0);
								Position penalty_plus(9.0, 1.0);

								// 時間経過を測る
								double pass_now = muGetTickCount() - runStart;
								//5秒を超えたら決められた位置に蹴る
								if (pass_now > DELAY_TIME){
									if (turnAroundBall_for_pass(data, muAngle(data.ball.position, penalty_minus) - data.position.angle) == 0){
										hardware.kicker.power = KICKER_MID_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}
								}
								if (turnAroundBall_for_pass(data, muAngle(data.ball.position, penalty_minus) - data.position.angle) == 0){
									hardware.kicker.power = KICKER_MID_POWER;
									// リスタート状態にする
									data.state = State::SetPlay::ReStart;
									last = now;
									state++;
								}
							}
						}
						//Step5: 止まる
						else if (state == 2) {
							// 停止
							stop();

							// 1.0秒経過したら次へ
							if (now - last > 1000) {
								last = now;
								state++;
							}
						}
						// Step6: 終了
						else {
							// ストップ
							data.action = Action::Stop;
							data.state = State::SetPlay::ReStart;
							data.role = Role::Beta;
						}
					}
					// ボールが見えない
					else {
						// とりあえず敵コートに進む
						moveto(data, 5.0, 0.0, 0.0);
					}
				}
				// その他のみなさん
				else stop();
			}
		}
		// 時間切れ
		else data.action = Action::Stop;
	}
}

								
								
		//				else if (state == 1) {
		//					MuVector vec1, vec2;
		//					double width1 = 0.5, width2 = 0.7;
		//					double angle1, angle2, goAngle;
		//					if (direction == 0) goAngle = data.ball.angle - M_PI / 2.0; // 右に蹴る
		//					else                goAngle = data.ball.angle + M_PI / 2.0; // 左に蹴る
		//					vec1 = muVector(data.goal.position.x - data.position.x, data.goal.position.y - data.position.y - width1 * 0.5);
		//					vec2 = muVector(data.goal.position.x - data.position.x, data.goal.position.y - data.position.y + width1 * 0.5);
		//					angle1 = fabs(muTheta2(vec1, vec2));
		//					vec1 = muVector(data.goal.position.x - data.position.x, data.goal.position.y - data.position.y - width2 * 0.5);
		//					vec2 = muVector(data.goal.position.x - data.position.x, data.goal.position.y - data.position.y + width2 * 0.5);
		//					angle2 = fabs(muTheta2(vec1, vec2));

		//					// 進む
		//					move(0.1, goAngle, data.ball.angle);

		//					// 角度が決まったら次へ
		//					if ((fabs(data.goal.angle) > angle1 && fabs(data.goal.angle) < angle2) || now - last > 1000){
		//						last = now;
		//						state++;
		//					}
		//				}
		//				// Step3: ボールに近づく
		//				else if (state == 2) {
		//					move(0.3, 0.0, data.ball.angle);

		//					// ボールを持ったら次へ
		//					if (data.haveBall) {
		//						last = now;
		//						state++;
		//					}
		//				}
		//				// Step4: ボールを蹴る
		//				else if (state == 3) {
		//					// 少し進む
		//					move(0.3, 0.0, 0.0);

		//					// 1.0秒経過したらキックして次へ
		//					if (now - last > 1000) {
		//						hardware.kicker.power = KICKER_HIGH_POWER;
		//						last = now;
		//						state++;
		//					}
		//				}
		//				// Step5: 止まる
		//				else if (state == 4) {
		//					// 停止
		//					stop();

		//					// 1.0秒経過したら次へ
		//					if (now - last > 1000) {
		//						last = now;
		//						state++;
		//					}
		//				}
		//				// Step6: 終了
		//				else {
		//					// ストップ
		//					data.action = Action::Stop;
		//					data.state = State::SetPlay::ReStart;
		//					data.role = Role::Beta;
		//				}
		//			}
		//			// ボールが見えない
		//			else {
		//				// とりあえず敵コートに進む
		//				moveto(data, 6.0, 0.0, 0.0);
		//			}
		//		}
		//		// その他のみなさん
		//		else stop();
		//	}
		//}
		//// 時間切れ
		//else data.action = Action::Stop;
//	}
//}

// --------------------------------------------------------------------------
// Behavior::posMyPenaltyKick(データ)
// ペナルティキックポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posMyPenaltyKick(Data &data)
{
	// カウント開始
	if (data.state == State::Init) {
		data.state = State::SetPlay::NotReady;
		posStart = muGetTickCount();
	}
	// ポジショニング中
	else {
		// 時間経過を測る
		double now = muGetTickCount() - posStart;

		// まだ10秒経っていない
		if (now < SETPLAY_TIME_INFINITE) {
			// Alphaさん
			if (data.role == data.team_nearestball_role) {
				// 目標位置
				double X = 0.5;//CENTER_RADIUS/2.0;
				double Y = 0.0;
				double R = 0.0;

				// 目標位置に移動
				if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE)) data.state = State::SetPlay::Ready;
			}
			//// Betaさん
			//else if (data.role == data.team_nearestball2nd_role) {
			//	//// 基準位置を計算
			//	//double x = BETA_MY_CORNERKICK_X;
			//	//double y = BETA_MY_CORNERKICK_Y;
			//	//double angle = muAngle(alpha.ball.position, penalty);

			//	// 目標位置を計算
			//	double X = 6.0;//alpha.ball.position.x + x * cos(angle) - y * sin(angle);
			//	double Y = 2.0;//alpha.ball.position.y + x * sin(angle) + y * cos(angle);
			//	double R = 0.0;//muAngle(data.position, alpha.ball.position);

			//	// 目標位置に移動
			//	if (moveto(data, X, Y, R, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
			//}
			// その他のみなさん
			else {
				// ホームポジションに戻る
				if (home(data)) data.state = State::SetPlay::Ready;
			}
		}
		// 時間切れで停止
		else stop();
	}
}

// --------------------------------------------------------------------------
// Behavior::runOppPenaltyKick(データ)
// 相手ペナルティキック
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runOppPenaltyKick(Data &data)
{
	static double loss;

	// 初期化
	if (data.state == State::Init) {
		loss = 0;
		data.state = State::SetPlay::Ready;
		runStart = posStart = muGetTickCount();
	}
	// 実行中
	else {
		// 時間経過を測る
		double now = muGetTickCount() - runStart;

		// 制限時間内
		if (now < SETPLAY_TIME_LIMIT) {
			// ポジショニングできていない
			if (data.state == State::SetPlay::NotReady) {
				posOppFreeKick(data);
				loss = now;
			}
			// ポジショニングできた
			else {
				now -= loss;

				// 停止
				stop();

				// 1秒待つ
				if (now > 1000) {
					// 仲間の行動
					int teamMoveBall = 0;
					for (int i = 0; i < MAX_ROBOT_NUM; i++) {
						if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
							// 誰かがインプレイになっている
							if (data.teammates[i].action == Action::InPlay) teamMoveBall = 1;
						}
					}

					// ボールが動いたらインプレイ
					if (checkMoveBall(data) || teamMoveBall) {
						data.action = Action::InPlay;
						data.state = State::SetPlay::ReStart;
					}
				}
			}
		}
		// 時間切れ
		else {
			data.action = Action::InPlay;
			data.state = State::SetPlay::TimeOver;
		}
	}
}

// --------------------------------------------------------------------------
// Behavior::posOppPenaltyKick(データ)
// 相手ペナルティキック時のポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posOppPenaltyKick(Data &data)
{
	printf("Position Opp Penalty Kick    \n");

	// 初期化
	if (data.state == State::Init) {
		data.state = State::SetPlay::NotReady;
		posStart = muGetTickCount();
	}
	// ポジショニング中
	else {
		// 時間経過を測る
		double now = muGetTickCount() - posStart;

		// 制限時間内
		if (now < SETPLAY_TIME_INFINITE) {
			if(home(data, MOVE_AVOID_OPP_SETPLAY)) data.state = State::SetPlay::Ready;
			//// ボールが見える
			//if (data.ball.distance > 0.0) {
			//	// Alphaさん
			//	if (data.role == Role::Alpha) {
			//		// 基準位置を計算
			//		double X/*x*/ = -3.0;//ALPHA_OPP_CORNERKICK_X;
			//		double Y/*y*/ = 2.0;//ALPHA_OPP_CORNERKICK_Y;
			//		double R/*angle*/ = data.ball.angle;//muAngle(data.myGoal.position, data.ball.position);

			//		//// 目標位置を計算
			//		//double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
			//		//double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
			//		//double R = muAngle(data.position, data.ball.position);
			//		//if (X < -FIELD_HEIGHT/2.0 + 1.5) X = -FIELD_HEIGHT/2.0 + 1.5;

			//		// ポジショニング完了したらReady
			//		if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE | MOVE_AVOID_GOAL_AREA)) data.state = State::SetPlay::Ready;
			//	}
			//	// Betaさん
			//	else if (data.role == Role::Beta) {
			//		// 基準位置を計算
			//		double X/*x*/ = -3.0;//BETA_OPP_CORNERKICK_X;
			//		double Y/*y*/ = -2.0;//(data.ball.position.y > 0.0) ? BETA_OPP_CORNERKICK_Y : -BETA_OPP_CORNERKICK_Y;
			//		double R/*angle*/ = data.ball.angle;//muAngle(data.myGoal.position, data.ball.position);

			//		//// 目標位置を計算
			//		//double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
			//		//double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
			//		//double R = muAngle(data.position, data.ball.position);
			//		//if (X < -FIELD_HEIGHT/2.0 + 5.0) X = -FIELD_HEIGHT/2.0 + 5.0;

			//		// 目標位置に移動
			//		if (moveto(data, X, Y, R, MOVE_AVOID_OPP_SETPLAY)) data.state = State::SetPlay::Ready;
			//	}
			//	// その他のみなさん
			//	else {
			//		// ホームポジションに戻る
			//		if (home(data, MOVE_AVOID_OPP_SETPLAY)) data.state = State::SetPlay::Ready;
			//	}
			//}
			//// ボールが見えない
			//else {
			//	// ホームポジションに戻る
			//	if (home(data)) data.state = State::SetPlay::Ready;
			//}
		}
		// 時間切れで停止
		else stop();
	}
}