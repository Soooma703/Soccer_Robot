#include "./setplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::runMyGoalKick(データ)
// フリーキック
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runMyGoalKick(Data &data)
{
    static int state, goalkick_flag;
    static double loss, last, ball_last;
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
        // AlphaとBetaの情報
        Teammate alpha, beta;
        for (int i = 0; i < MAX_ROBOT_NUM; i++) {
            if (data.teammates[i].available) {
				if (data.teammates[i].role == ALPHA) alpha = data.teammates[i];
				if (data.teammates[i].role == BETA)  beta = data.teammates[i];
            }
        }

        // 時間経過を測る
        double now = muGetTickCount() - runStart;

        // 制限時間内
        if (now < SETPLAY_TIME_LIMIT) {
            // ポジショニングできていない
            if (data.state == State::SetPlay::NotReady) {
                posMyGoalKick(data);
                loss = now;
            }
            // ポジショニングできた
            else {
                // Alphaさん
				if (data.role == ALPHA) {
                    now -= loss;

					// ループボール
					//data.hardware.variablekicker.height = KICKER_MID; //KICKER_VERY_HIGH;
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
							if (now > 1000) {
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
							else {
								// 時間経過を測る
								double pass_now = muGetTickCount() - runStart;

								//DELAY_TIMEの秒数を超えたら決められた位置に蹴る
								if (pass_now > DELAY_TIME) {
									if (turnAroundBall_for_pass(data, muAngle(data.position.x, data.position.y, (data.position.x + BETA_MY_GOALKICK_X), (data.position.x + BETA_MY_GOALKICK_Y), 0.0) - data.position.angle) == 0) {
										hardware.kicker.power = KICKER_MIN_POWER;
										//hardware.kicker.power = KICKER_LOW_POWER;

										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}
								}

								//角度の閾値以内に5回入ったかを確認
								if (fabs(data.passdeg.raw.angle) < M_PI / 2.0) {
									if (turnAroundBall_for_pass(data, data.passdeg.raw.angle) == 0) {
										//角度の閾値以内に入らなければ最初からカウントし直し
										goalkick_flag = 0;
									}
									else {
										goalkick_flag++;
									}
									if (goalkick_flag == 2) {
										hardware.kicker.power = KICKER_MIN_POWER;
										//hardware.kicker.power = KICKER_LOW_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}
								}
								else {

									if (turnAroundBall_for_pass(data, muAngle(data.position, data.goal.position) - data.position.angle) == 0) {
										//角度の閾値以内に入らなければ最初からカウントし直し
										goalkick_flag = 0;
									}
									else {
										goalkick_flag++;
									}
									if (goalkick_flag == 2) {
										hardware.kicker.power = KICKER_MIN_POWER;
										//hardware.kicker.power = KICKER_LOW_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}

								}
							}
						}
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
                            // 基準位置を計算
                            double x = BETA_MY_GOALKICK_X;
                            double y = BETA_MY_GOALKICK_Y;
                            double angle = muAngle(alpha.position, alpha.ball.position);

                            // 目標位置を計算
                            double X = alpha.ball.position.x + x * cos(angle) - y * sin(angle);
                            double Y = alpha.ball.position.y + x * sin(angle) + y * cos(angle);
                            double R = muAngle(data.position, alpha.ball.position);

                            // 軸を調整
                            moveto(data, X, Y, R);

                            // ボールが動いたら次へ (Alphaからパス信号を受けたら次へ)
                            if (checkMoveBall(data)) {
                                last = now;
                                state++;
                            }
                        }
                        // Step2: アプローチ
                        else if (state == 1) {
                            //// 停止
                            //stop();
                            
                            // PD制御 sway調整
                            const double P = 4.0, D = 20.0;
                            double sub = 0.0;
                            static double sway;
                            sub = fabs(data.ball.angle);
                            sway = (P * sub) + (D * (sub - ball_last));
                            ball_last = sub;

                            move(sway, (data.ball.angle > 0.0) ? M_PI/2.0 : -M_PI/2.0, data.ball.angle);


                            // 2.0秒経過したら次へ
                            if (now - last > 2000) {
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
// Behavior::posMyGoalKick(データ)
// フリーキックポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posMyGoalKick(Data &data)
{
	//ポジショニング位置
	//Position goalkick_minus(-1.0, -2.0);
	//Position goalkick_plus(-1.0, 2.0);
	Position goalkick_minus(-2.6, -5.0);
	Position goalkick_plus(-2.6, 5.0);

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
            // ボールが見えないとき
			if (data.role == 0) {
				switch (data.role){
				case Role::Alpha:
					moveto(data, -5.0, 5.0, 0.0, 0);
					//moveto(data, -2.0, 2.0, 0.0, 0);
					break;
				case Role::Beta:
					moveto(data, -5.0, 5.0, 0.0, 0);
					//moveto(data, -2.0, -2.0, 0.0, 0);
					break;
				default:
					home(data);
					break;
				}
			}
            //if (data.ball.distance > 0.0) {
                // Alphaさん
			else if (data.role == 1) {
                    // 基準位置を計算
                    double x = ALPHA_MY_GOALKICK_X;
                    double y = ALPHA_MY_GOALKICK_Y;
					double angle = muAngle(data.ball.position, (data.ball.position.y > 0.0) ? goalkick_plus : goalkick_minus);

                    // 目標位置を計算
                    double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                    double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                    double R = muAngle(data.position, data.goal.position);
					//printf("X_go = %d \n", X);
					//printf("Y_go = %d \n", Y);
					//printf("R_go = %d \n", R);

					// 目標位置に移動
                    if (moveto(data, X, Y, R, MOVE_AVOID_BALL|MOVE_AVOID_OBSTACLE)) data.state = State::SetPlay::Ready;
                }
                // Betaさん
				else if (data.role == 2 ) {
					if (data.ball.distance > 0.0){
						// 基準位置を計算
						double x = BETA_MY_GOALKICK_X;
						double y = BETA_MY_GOALKICK_Y;
						double angle = muAngle(data.ball.position, (alpha.ball.position.y > 0.0) ? goalkick_plus : goalkick_minus);

						// 目標位置を計算
						double X = alpha.ball.position.x + x * cos(angle) - y * sin(angle);
						double Y = alpha.ball.position.y + x * sin(angle) + y * cos(angle);
						double R = muAngle(data.position, alpha.ball.position); 
						//printf("ryogonobaka");
						//printf("X_go = %lf \n", X);
						//printf("Y_go = %lf \n", Y);
						//printf("R_go = %lf \n", R);
						// 目標位置に移動
						if (moveto(data, X, Y, R, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
					}
					else{
						// 基準位置を計算
						double x = BETA_MY_GOALKICK_X;
						double y = BETA_MY_GOALKICK_Y;
						double angle = 0.0;

						// 目標位置を計算
						double X = alpha.ball.position.x + x * cos(angle) - y * sin(angle);
						double Y = alpha.ball.position.y + x * sin(angle) + y * cos(angle);
						double R = 0.0;
						//printf("ryogonobaka");
						//printf("X_go = %lf \n", X);
						//printf("Y_go = %lf \n", Y);
						//printf("R_go = %lf \n", R);
						// 目標位置に移動
						moveto(data, X, Y, R, MOVE_AVOID_MY_SETPLAY);
					}
                }
                // その他のみなさん
                else {
                    // ホームポジションに戻る
                    if (home(data, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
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

// --------------------------------------------------------------------------
// Behavior::runOppGoalKick(データ)
// 相手フリーキック
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runOppGoalKick(Data &data)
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
		//ボールが動いたら感知してボールを取りに行く20180503//
		if (checkNearestBall(data)){
			if (checkMoveBall(data)){
				data.action = Action::InPlay;
				data.state = State::SetPlay::ReStart;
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
// Behavior::posOppGoalKick(データ)
// 相手フリーキック時のポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posOppGoalKick(Data &data)
{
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
            // ボールが見えないとき
			if (data.role == 0) {
				switch (data.role){
				case Role::Alpha:
					moveto(data, 5.0, 5.0, 0.0, 0);
					break;
				case Role::Beta:
					moveto(data, 5.0, -5.0, 0.0, 0);
					break;
				default:
					home(data);
					break;
				}
			}
            //if (data.ball.distance > 0.0) {
                // Alphaさん
			else if (data.role == 1) {
                    // 基準位置を計算
                    double x = ALPHA_OPP_GOALKICK_X;
                    double y = ALPHA_OPP_GOALKICK_Y;
                    double angle = muAngle(data.myGoal.position, data.ball.position);

                    // 目標位置を計算
                    double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                    double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                    double R = muAngle(data.position, data.ball.position);

                    // ポジショニング完了したらReady
					if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_BALL2OBS)) data.state = State::SetPlay::Ready;
                }
                // Betaさん
				else if (data.role == 2) {
                    // 基準位置を計算
                    double x = BETA_OPP_GOALKICK_X;
                    double y = (data.ball.position.y > 0.0) ? BETA_OPP_GOALKICK_Y : -BETA_OPP_GOALKICK_Y;
                    double angle = muAngle(data.myGoal.position, data.ball.position);

                    // 目標位置を計算
                    double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                    double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                    double R = muAngle(data.position, data.ball.position);

                    // 目標位置に移動
					if (moveto(data, X, Y, R, MOVE_AVOID_OPP_SETPLAY | MOVE_AVOID_BALL2OBS)) data.state = State::SetPlay::Ready;
                }
     //           // Gammaさん
     //           else if (data.role == Role::Gamma) {
     //               // 目標位置を計算
     //               double X = GAMMA_HOME_POSITION_X;
     //               double Y = 0.0;
     //               double R = muAngle(data.position, data.ball.position);

     //               // 目標位置に移動
					//if (moveto(data, X, Y, R, MOVE_AVOID_OPP_SETPLAY | MOVE_AVOID_BALL2OBS)) data.state = State::SetPlay::Ready;
     //           }
                // その他のみなさん
                else {
                    // ホームポジションに戻る
					if (home(data, MOVE_AVOID_OPP_SETPLAY | MOVE_AVOID_BALL2OBS)) data.state = State::SetPlay::Ready;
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