#include "./setplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::runMyThrowIn(データ)
// スローイン
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runMyThrowIn(Data &data)
{
    static int state, throwin_flag;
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
				if (data.teammates[i].role == data.team_nearestball_role) alpha = data.teammates[i];
				if (data.teammates[i].role == data.team_nearestball2nd_role)  beta = data.teammates[i];
            }
        }

        // 時間経過を測る
        double now = muGetTickCount() - runStart;

        // 制限時間内
        if (now < SETPLAY_TIME_LIMIT) {
            // ポジショニングできていない
            if (data.state == State::SetPlay::NotReady) {
                posMyThrowIn(data);
                loss = now;
            }
            // ポジショニングできた
            else {
                // Alphaさん
				if (data.role == ALPHA) {
					// キッカー高さ
					// パス
					/*
					if (data.formation == 2)      data.hardware.variablekicker.height = KICKER_GROUNDER;// KICKER_MID;
					else if (data.formation == 1) data.hardware.variablekicker.height = KICKER_GROUNDER;
					else                          data.hardware.variablekicker.height = KICKER_GROUNDER;
					*/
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
							if (now > DELAY_TIME) {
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

								//DELAY_TIMEの秒数を超えたら決められた位置に蹴る
								if (pass_now > DELAY_TIME){
									if (turnAroundBall_for_pass(data, muAngle(data.position.x, data.position.y, (data.position.x + BETA_MY_KICKOFF_X), (data.position.x + BETA_MY_KICKOFF_Y), 0.0) - data.position.angle) == 0){
										hardware.kicker.power = KICKER_MIN_POWER;
										//hardware.kicker.power = KICKER_LOW_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}
								}

								//角度の閾値以内に5回入ったかを確認
								if (fabs(data.passdeg.raw.angle) < M_PI/2.0){
									if (turnAroundBall_for_pass(data, data.passdeg.raw.angle) == 0){
										//角度の閾値以内に入らなければ最初からカウントし直し
										throwin_flag = 0;
									}
									else{
										throwin_flag++;
									}
									if (throwin_flag == 1){
										hardware.kicker.power = KICKER_MIN_POWER;
										//hardware.kicker.power = KICKER_LOW_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}
								}
								else{

									if (turnAroundBall_for_pass(data, muAngle(data.position, data.goal.position) - data.position.angle) == 0){
										//角度の閾値以内に入らなければ最初からカウントし直し
										throwin_flag = 0;
									}
									else{
										throwin_flag++;
									}
									if (throwin_flag == 1){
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
                        // Step3: パス後
                        else if (state == 2) {
                            // 停止
                            //move(0.0, data.ball.angle + M_PI, 0.0);

                            //// 1.0秒経過したら次へ
                            //if (now - last > 1000) {
                            //    last = now;
                            //    state++;
                            //} 

                            // 1.0秒経過したら2秒待機して次へ（改良1）
                            if (now - last > 1000) {

                                // 停止して待機
                                stop();

                                //2秒経過したら次へ
                                if (now - last > 3000) {
                                    last = now;
                                    state++;
                                }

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
				else if (data.role == data.team_nearestball2nd_role) {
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
							//	// 軸を調整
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


							// PD制御 sway調整
							const double P = 7.0, D = 2.0;
							//double last = 0.0;//上の初期化に入れた
							double sub_get = 0.0;
							static double sway_get;
							static double ball_last_get = fabs(data.ball.angle);
							sub_get = fabs(data.ball.angle);
							sway_get = (P * sub_get) + (D * (sub_get - ball_last_get));
							ball_last_get = sub_get;

							data.O_state = OffenceState::support_FarBall;
							move(sway_get, (data.ball.angle > 0.0) ? M_PI / 2.0 : -M_PI / 2.0, data.ball.angle);



							// 1.0秒経過したら次へ
							if (now - last > 5000 || check_plusMoveBall(data) || check_touchBall(data)) {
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
// Behavior::posMyThrowIn(データ)
// スローインポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posMyThrowIn(Data &data)
{
    static Position lastBallPosition = data.ball.position;


    // 初期化
    if (data.state == State::Init) {
        data.state = State::SetPlay::NotReady;
        posStart = muGetTickCount();
        //lastBallPosition = data.ball.position;
    }
    // ポジショニング中
    else {
		/*
        // フォーメーション選択
        const double threshold = 0.5;

        // ボールが自軍フィールド内
        if (data.ball.position.x < -1.0) {
            if (muDistance(data.ball.position, lastBallPosition) > threshold) {
                lastBallPosition = data.ball.position;
                data.formation = 2;
            }
        }
        // ボールがパスエリア付近
        else if (data.ball.position.x < 2.0) {
            if (muDistance(data.ball.position, lastBallPosition) > threshold) {
                lastBallPosition = data.ball.position;
                data.formation = 1;
            }
        }
        // その他
        else {
            if (muDistance(data.ball.position, lastBallPosition) > threshold) {
                lastBallPosition = data.ball.position;
                data.formation = 0;
            }
        }
		*/

        // AlphaとBetaの情報
        Teammate alpha, beta;
        for (int i = 0; i < MAX_ROBOT_NUM; i++) {
            if (data.teammates[i].available) {
				if (data.teammates[i].role == data.team_nearestball_role) alpha = data.teammates[i];
				if (data.teammates[i].role == data.team_nearestball2nd_role)  beta = data.teammates[i];
            }
        }

		//シュートポイントの選択（ポジショニングのため）
		int count_i;
		double distance[7];
		double mindis = 20.0;
		for (int i = 0; i < 7; i++){
			distance[i] = muDistance(alpha.ball.position.x, alpha.position.y, shootpoints[i].x, shootpoints[i].y);
			//distance[i] = muDistance(data.ball.position.x, data.position.y, shootpoints[i].x, shootpoints[i].y);

			if (mindis > distance[i]){
				mindis = distance[i];
				count_i = i;
			}

		}
		/*
		for (int i = 0; i < 7; i++){
		//printf("shootpos_x = %lf ,, shootpos_y = %lf\n", shootpoints[i].x, shootpoints[i].y);
		printf("shootpos_x = %lf ,, shootpos_y = %lf\n", data.ball.position.x, data.position.y);
		//printf("throwin_dis = %lf\n", distance[i]);
		}
		*/
		Position shootPos(shootpoints[count_i].x, shootpoints[count_i].y);
		printf("shootpos_x = %lf ,, shootpos_y = %lf\n", shootpoints[count_i].x, shootpoints[count_i].y);

        // 時間経過を測る
        double now = muGetTickCount() - posStart;

        // 制限時間内
        if (now < SETPLAY_TIME_INFINITE) {
            // ボールが見えていないとき
			if (data.role == 0) {
				//if (home(data)) data.state = State::SetPlay::Ready;  //moeko

				//switch (data.role){
				//case Role::Alpha:
				//	if (data.teammates[1].available)
				//	home(data);
				//	//moveto(data, 7.0, 5.0, 0.0, 0);
				//	break;
				//case Role::Beta:
				//	home(data);
				//	//moveto(data, 7.0, -5.0, 0.0, 0);
				//	break;
				//default:
				//	home(data);
				//	break;
				//}

			}
            //if (data.ball.distance > 0.0) {
                // Alphaさん
			else if (data.role == 1) {
                    // 基準位置を計算
                    double x = ALPHA_MY_THROWIN_X;
                    double y = ALPHA_MY_THROWIN_Y;
                    double angle = muAngle(data.ball.position, data.center.position);

                    // ボールが自軍フィールド内
					if (data.position.x < -1.0) {
						x = ALPHA_MY_THROWIN_X;
						y = ALPHA_MY_THROWIN_Y;
                        angle = muAngle(data.ball.position, data.goal.position);
                    }
					else{  // ボールが敵陣内
						x = ALPHA_MY_THROWIN_X;
						y = ALPHA_MY_THROWIN_Y;
						angle = muAngle(data.ball.position, data.goal.position);
					}

                    // 目標位置を計算
                    double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                    double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                    double R = muAngle(data.position, data.ball.position);
					//printf("X_th = %d \n", X);
					//printf("Y_th = %d \n", Y);
					//printf("R_th = %d \n", R);

                    // 目標位置に移動
                    if (moveto(data, X, Y, R, MOVE_AVOID_BALL|MOVE_AVOID_OBSTACLE)) data.state = State::SetPlay::Ready;
                }
                // Betaさん
				else if (data.role == 2) {
					if (data.ball.distance > 0.0){
						// 基準位置を計算
						double x = BETA_MY_THROWIN_X;
						double y = BETA_MY_THROWIN_Y;
						double angle = muAngle(alpha.ball.position, data.center.position);//double angle = muAngle(alpha.ball.position, data.center.position);

						// ボールが自軍フィールド内
						if (data.position.x < -1.0) {
							x = BETA_MY_THROWIN_X;
							y = BETA_MY_THROWIN_Y;
							angle = muAngle(alpha.ball.position, data.goal.position);
						}
						else{  // ボールが敵陣内
							x = distance[count_i];
							y = BETA_MY_THROWIN_Y;
							angle = muAngle(alpha.ball.position, data.goal.position);
						}


						// 目標位置を計算
						double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
						double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
						double R = muAngle(data.position, data.ball.position);
						//printf("X_th = %d \n", X);
						//printf("Y_th = %d \n", Y);
						//printf("R_th = %d \n", R);
						//double X = alpha.ball.position.x + x * cos(angle) - y * sin(angle);
						//double Y = alpha.ball.position.y + x * sin(angle) + y * cos(angle);
						//double R = muAngle(alpha.position, alpha.ball.position);

						// 目標位置に移動
						if (moveto(data, X, Y, R, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
					}
					else{
						// 目標位置を計算
						double X = alpha.position.x + BETA_MY_THROWIN_X;
						double Y = alpha.position.y + BETA_MY_THROWIN_Y;
						double R = 0.0;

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
// Behavior::runOppThrowIn(データ)
// 相手スローイン
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runOppThrowIn(Data &data)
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
				printf("not potiosion\n");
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

				//ballに一番近い選手を見つける
				//checkTeamNearBall_target(data);
				////チームの誰がボールを持っているか
				//checkTeam2ndNearBall_target(data);

				//if (data.role == data.team_nearestball_role || data.role == data.team_nearestball2nd_role) {
				//	if (checkMoveBall(data)){
				//		data.action = Action::InPlay;
				//		data.state = State::SetPlay::ReStart;
				//	}
				//	else{}
				//}
				//else{}

				//ボールが動いたら感知してボールを取りに行く20180503//
				if (checkNearestBall(data)){
					if (checkMoveBall(data)){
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
// Behavior::posOppThrowIn(データ)
// 相手スローイン時のポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posOppThrowIn(Data &data)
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
            // ボールが見える
			if (data.role == 0) {
				//if (home(data)) data.state = State::SetPlay::Ready;//moeko

				switch (data.role){
				case Role::Alpha:
					moveto(data, -5.0, 5.0, 0.0, 0);
					break;
				case Role::Beta:
					moveto(data, -5.0, -5.0, 0.0, 0);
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
                    double x = ALPHA_OPP_THROWIN_X;
                    double y = ALPHA_OPP_THROWIN_Y;
                    double angle = muAngle(data.myGoal.position, data.ball.position);

                    // 目標位置を計算
                    double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                    double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                    double R = muAngle(data.position, data.ball.position);
                    if (X < -FIELD_HEIGHT/2.0 + 1.5) X = -FIELD_HEIGHT/2.0 + 1.5;

                    // ポジショニング完了したらReady
					if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_BALL2OBS)) data.state = State::SetPlay::Ready;
                }
                // Betaさん
				else if (data.role == 2) {
                    // 基準位置を計算
                    double x = BETA_OPP_THROWIN_X;
                    double y = (data.ball.position.y > 0.0) ? BETA_OPP_THROWIN_Y : -BETA_OPP_THROWIN_Y;
                    double angle = muAngle(data.myGoal.position, data.ball.position);

                    // 目標位置を計算
                    double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                    double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                    double R = muAngle(data.position, data.ball.position);
                    if (X < -FIELD_HEIGHT/2.0 + 5.0) X = -FIELD_HEIGHT/2.0 + 5.0;

                    // 目標位置に移動
					if (moveto(data, X, Y, R, MOVE_AVOID_OPP_SETPLAY | MOVE_AVOID_BALL2OBS)) data.state = State::SetPlay::Ready;
                }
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