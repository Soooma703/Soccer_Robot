#include "./setplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::runMyKickOff(データ)
// キックオフ
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runMyKickOff(Data &data)
{

	static int state;
	static double loss, last, ball_last;
	static int kickoff_flag;
	static int flag_count;
	static int ALPHA;
	static int BETA;

	// 初期化
	if (data.state == State::Init) {
		// 変数の初期化
		state = 0;
		loss = 0.0;
		last = muGetTickCount();
		ball_last = fabs(data.ball.angle);//前回のボール位置(angle) 
		data.state = State::SetPlay::NotReady;
		runStart = posStart = muGetTickCount();
		ALPHA = data.team_nearestball_role;
		BETA = data.team_nearestball2nd_role;
	}
	// 実行中
	else {
		// AlphaとBetaの情報 alpha and beta's information
		Teammate alpha, beta;
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].available) {
				if (data.teammates[i].role == ALPHA) alpha = data.teammates[i];
				//if (data.teammates[i].role == ALPHA) beta = data.teammates[i];
				if (data.teammates[i].role == BETA)  beta = data.teammates[i];
			}
		}

		// 時間経過を測る measurement time
		double now = muGetTickCount() - runStart;

		// 制限時間内 into setplay's limit time
		if (now < SETPLAY_TIME_LIMIT) {//SETPLAY_TIME_LIMIT
			// ポジショニングできていない
			if (data.state == State::SetPlay::NotReady) {
				posMyKickOff(data);
				loss = now;
			}
			// ポジショニングできた
			else {
				// Alphaさん
				if (data.role == ALPHA) {
					// グラウンダーパス pass
					data.hardware.variablekicker.height = KICKER_GROUNDER;

					// Betaが準備できていない
					if (beta.state == State::SetPlay::NotReady && now < DELAY_TIME_FOR_WAIT_BETA) {
						// 停止して待機
						stop();
						loss = now;
					}
					// 準備完了！
					else {
						now -= loss;

						// Step1: 向きを合わせる
						if (state == 0) {
							// ボールの方を向く
							move(0.0, 0.0, data.ball.angle);
							printf("state=%d\n", state);
							// 1.0秒経過したら次へ
							if (now > 500) {
								last = now;
								state++;
							}
						}
						// Step2: ボールに近づく

						else if (state == 1) {


							// ボールを持ったら次へ
							if (data.haveBall == 0) {
								// ボールに向かって前進
								move(0.4, 0, data.ball.angle);
								printf("state=%d\n", state);
								// パス
							}
							else{
								// 時間経過を測る
								double pass_now = muGetTickCount() - runStart;
								//1秒を超えたら決められた位置に蹴る
								if (pass_now > DELAY_TIME){
									if (turnAroundBall_for_pass(data, muAngle(data.position.x, data.position.y, (data.position.x + BETA_MY_KICKOFF_X), (data.position.x + BETA_MY_KICKOFF_Y), 0.0) - data.position.angle) == 0){
										hardware.kicker.power = KICKER_MIN_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}
								}

								//角度の閾値以内に5回入ったかを確認
								if (fabs(data.passdeg.raw.angle) < M_PI){  //味方が周りにいる
									if (turnAroundBall_for_pass(data, data.passdeg.raw.angle) == 0){
										//角度の閾値以内に入らなければ最初からカウントし直し
										flag_count = 0;
									}
									else{
										flag_count++;
									}
									if (flag_count == 2){
										hardware.kicker.power = KICKER_MIN_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}
								}
								else{//味方が周りにいない（data.passdeg.raw.angle=4）ときは決められた位置に蹴る
									if (turnAroundBall_for_pass(data, muAngle(data.position.x, data.position.y, (data.position.x + BETA_MY_KICKOFF_X), (data.position.x + BETA_MY_KICKOFF_Y), 0.0) - data.position.angle) == 0){
										flag_count = 0;
									}
									else{
										flag_count++;
									}
									if (flag_count == 2){
										hardware.kicker.power = KICKER_MIN_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;

									}

								}
							}
						}
						/*
						else if (state == 1) {

						// ボールを持ったら次へ
						if (data.haveBall == 0) {
						move(0.4, 0, data.ball.angle);
						printf("state=%d\n", state);
						}else{
						// パス
						if (turnAroundBall_for_pass(data, data.passdeg.raw.angle)){

						hardware.kicker.power = KICKER_MIN_POWER;

						// リスタート状態にする
						data.state = State::SetPlay::ReStart;
						last = now;
						state++;
						}
						}

						}
						*/

						//	hardware.kicker.power = KICKER_MIN_POWER;

						//	// リスタート状態にする
						//	data.state = State::SetPlay::ReStart;
						//	last = now;
						//	state++;
						//}
						//else{

						//}
						//kickoff_flag = 0;

						//if (now > 6000) {
						//	kickoff_flag = 1;
						//}
						//else{
						//	stop();
						//}
						//if (kickoff_flag = 1){
						//	hardware.kicker.power = KICKER_MIN_POWER;   //KICKER_LOW_POWER;

						//	// リスタート状態にする
						//	data.state = State::SetPlay::ReStart;
						//	last = now;
						//	state++;
						//

						// Step3: 止まる
						else if (state == 2) {
							// 停止
							stop();

							// 1.0秒経過したら次へ
							if (now - last > 1000) {
								last = now;
								state++;
							}
						}
						// Step4: 終了
						else {
							// インプレイ
							data.action = Action::InPlay;
							data.state = State::SetPlay::ReStart;
							data.role = Role::Beta;
						}
					}
				}


				// Betaさん
				else if (data.role == BETA) {
					// Alphaが準備できていない
					if (alpha.state == State::SetPlay::NotReady) {
						// 停止して待機
						stop();
						loss = now;
					}
					// 準備完了！
					else {
						now -= loss;

						// Step1: 準備
						if (state == 0) {
							// 軸を調整
						//	move(2.0 * fabs(data.ball.angle), (data.ball.angle > 0.0) ? M_PI / 2.0 : -M_PI / 2.0, data.ball.angle);

						//	// ボールが動いたら次へ
						//	if (checkMoveBall(data)) {
						//		last = now;
						//		state++;
						//	}
						//}
						//// Step2: アプローチ
						//else if (state == 1) {
						//	//// ボールに向かう
						//	//move(0.5, data.ball.angle, data.ball.angle);


							// PD制御 sway調整S
							const double P = 8.0, D = 2.0;
							double sub = 0.0;
							static double sway;
							sub = fabs(data.ball.angle);
							sway = (P * sub) + (D * (sub - ball_last));
							ball_last = sub;

							move(sway, (data.ball.angle > 0.0) ? M_PI / 2.0 : -M_PI / 2.0, data.ball.angle);



							// 6.0秒経過したら次へ
							if (now - last > 6000 || data.ball.distance < 0.8) {
								last = now;
								state++;
							}
						}
						// Step3: 終了
						else {
							// インプレイ
							data.action = Action::InPlay;
							data.state = State::SetPlay::ReStart;
							data.role = Role::Alpha;
						}
					}
				}
				// その他のみなさん
				else {
					// 止まる
					stop();

					// ボールが(AlphaかBetaが)動いたらインプレイ
					if (checkNearestMoveBall(data) || alpha.action == Action::InPlay || beta.action == Action::InPlay) {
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
// Behavior::posMyKickOff(データ)
// キックオフポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posMyKickOff(Data &data)
{
	// 初期化
	if (data.state == State::Init) {
		data.state = State::SetPlay::NotReady;
		posStart = muGetTickCount();
	}
	// ポジショニング中
	else {
		// AlphaとBetaの情報
		Teammate alpha, beta;
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].available) {
				if (data.teammates[i].role == data.team_nearestball_role) alpha = data.teammates[i];
				if (data.teammates[i].role == data.team_nearestball2nd_role)  beta = data.teammates[i];
			}
		}

		// 時間経過を測る
		double now = muGetTickCount() - posStart;

		// 制限時間内
		if (now < SETPLAY_TIME_INFINITE) {
			// ボールが見える
			if (data.role == 0) {
				if (home(data)) data.state = State::SetPlay::Ready;
			}
				// Alphaさん
			else if (data.role == 1) {
					// 目標位置を計算
					double X = data.ball.position.x + ALPHA_MY_KICKOFF_X;
					double Y = data.ball.position.y + ALPHA_MY_KICKOFF_Y;
					double R = muAngle(data.position, data.ball.position);
					//printf("X_of = %d \n", X);
					//printf("Y_of = %d \n", Y);
					//printf("R_of = %d \n", R);
					// 目標位置に移動
					if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE)) data.state = State::SetPlay::Ready;
			}
				// Betaさん
			else if (data.role == 2) {
				if (data.ball.distance > 0.0){
					// 目標位置を計算
					double X = data.ball.position.x + BETA_MY_KICKOFF_X;
					double Y = data.ball.position.y + BETA_MY_KICKOFF_Y;
					double R = muAngle(data.position, data.ball.position);


					// 目標位置に移動
					if (moveto(data, X, Y, R, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
				}
				else{
					// 目標位置を計算
					double X = alpha.position.x + BETA_MY_KICKOFF_X;
					double Y = alpha.position.y + BETA_MY_KICKOFF_Y;
					double R = M_PI / 2;

					// 目標位置に移動
					moveto(data, X, Y, R, MOVE_AVOID_MY_SETPLAY);
				}
			}
				// その他のみなさん
			else {
					if (data.role != data.team_nearestball_role && data.role != data.team_nearestball2nd_role){
						// ホームポジションに戻る
						if (home(data, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
					}
				}
			}
	
		// 時間切れで停止
		else stop();
	}
}
// --------------------------------------------------------------------------
// Behavior::runOppKickOff(データ)
// 相手キックオフ
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runOppKickOff(Data &data)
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
                posOppKickOff(data);
                loss = now;
            }
            // ポジショニングできた
            else {
                now -= loss;

                // 停止
                stop();
				//avi1215
                //// 1秒待つ
                //if (now > 1000) {
                //    // 仲間の行動
                //    int teamMoveBall = 0;
                //    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
                //        if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
                //            // 誰かがインプレイになっている
                //            if (data.teammates[i].action == Action::InPlay) teamMoveBall = 1;
                //        }
                //    }

                //    // ボールが動いたらインプレイ
                //    if (checkNearestMoveBall(data) || teamMoveBall) {
                //        data.action = Action::InPlay;
                //        data.state = State::SetPlay::ReStart;
                //    }
                //}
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
// Behavior::posOppKickOff(データ)
// 相手キックオフ時のポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posOppKickOff(Data &data)
{
    // 初期化
    if (data.state == State::Init) {
        data.state = State::SetPlay::NotReady;
        posStart = muGetTickCount();
    }
    // ポジショニング中
    else {
        // プレイヤーを数える
        int num = 0;
        for (int i = 0; i < MAX_ROBOT_NUM; i++) {
            if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) num++;
        }

        // 時間経過を測る
        double now = muGetTickCount() - posStart;

        // 制限時間内
        if (now < SETPLAY_TIME_INFINITE) {
            // ボールが見えない
			if (data.role == 0) {
				if (home(data)) data.state = State::SetPlay::Ready;
			}
            //if (data.ball.distance > 0.0) {
                // Alphaさん
			// ボールが見える
			else if (data.role == 1) {
                    // 目標位置を計算
                    double X = data.ball.position.x + ALPHA_OPP_KICKOFF_X;
                    double Y = data.ball.position.y + ALPHA_OPP_KICKOFF_Y;
                    double R = muAngle(data.position, data.ball.position);

                    // ポジショニング完了したらReady
                    if (moveto(data, X, Y, R, MOVE_AVOID_BALL|MOVE_AVOID_OBSTACLE|MOVE_AVOID_GOAL_AREA)) data.state = State::SetPlay::Ready;
                }
                // Betaさん
                else if (data.role == 2) {
                    // 目標位置(α+β)
                    double X = DELTA_OPP_KICKOFF_X;
                    double Y = DELTA_OPP_KICKOFF_Y;
                    double R = muAngle(data.position, data.ball.position);

                    // 目標位置(α+β+γ)
                    if (num > 1) {
                        X = 0.8 * DELTA_OPP_KICKOFF_X;
                        Y = 0.5 * BETA_OPP_KICKOFF_Y;
                    }

                    // 目標位置(α+β+γ+δ)
                    if (num > 2) {
                        X = BETA_OPP_KICKOFF_X;
                        Y = BETA_OPP_KICKOFF_Y;
                    }

                    // 目標位置に移動
                    if (moveto(data, X, Y, R, MOVE_AVOID_OPP_SETPLAY)) data.state = State::SetPlay::Ready;
                }
                //// Gammaさん
                //else if (data.role == Role::Gamma) {
                //    // 目標位置(α+β+γ)
                //    double X = 0.8 * DELTA_OPP_KICKOFF_X;
                //    double Y = 0.5 * GAMMA_OPP_KICKOFF_Y;
                //    double R = muAngle(data.position, data.ball.position);

                //    // 目標位置(α+β+γ+δ)
                //    if (num > 2) {
                //        X = GAMMA_OPP_KICKOFF_X;
                //        Y = GAMMA_OPP_KICKOFF_Y;
                //    }

                //    // 目標位置に移動
                //    if (moveto(data, X, Y, R, MOVE_AVOID_OPP_SETPLAY)) data.state = State::SetPlay::Ready;
                //}
                //// Deltaさん
                //else if (data.role == Role::Delta) {
                //    // 目標位置(α+β+γ)
                //    double X = DELTA_OPP_KICKOFF_X;
                //    double Y = DELTA_OPP_KICKOFF_Y;
                //    double R = muAngle(data.position, data.ball.position);

                //    // 目標位置に移動
                //    if (moveto(data, X, Y, R, MOVE_AVOID_OPP_SETPLAY)) data.state = State::SetPlay::Ready;
                //}
                // その他のみなさん
                else {
                    // ホームポジションに戻る
                    if (home(data, MOVE_AVOID_OPP_SETPLAY)) data.state = State::SetPlay::Ready;
                }
            }
        //    // ボールが見えない
        //    else {
        //        // ホームポジションに戻る
        //        if (home(data)) data.state = State::SetPlay::Ready;
        //    }
        //}
        // 時間切れで停止
        else stop();
    }
}