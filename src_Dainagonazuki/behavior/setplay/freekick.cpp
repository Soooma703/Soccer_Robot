#include "./setplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::runMyFreeKick(データ)
// フリーキック
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runMyFreeKick(Data &data)
{
    static int state, freekick_flag;
    static double loss, last, ball_last;
	static int ALPHA;
	static int BETA;

        // ボール位置
    Position ball;
    ball.x = data.ball.position.x;
    ball.y = data.ball.position.y;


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
                posMyFreeKick(data);
                loss = now;
            }
            // ポジショニングできた
            else {
                // Alphaさん
				if (data.role == ALPHA) {
					// キッカー高さ
					/*
					if (data.formation == 3)      data.hardware.variablekicker.height = KICKER_GROUNDER;//KICKER_VERY_HIGH;
					else if (data.formation == 4) data.hardware.variablekicker.height = KICKER_GROUNDER;//KICKER_HIGH;
					else if (data.formation == 2) data.hardware.variablekicker.height = KICKER_GROUNDER;
					else if (data.formation == 1) data.hardware.variablekicker.height = KICKER_GROUNDER;
					else                          data.hardware.variablekicker.height = KICKER_GROUNDER;
					*/
					data.hardware.variablekicker.height = KICKER_GROUNDER;
					//data.hardware.variablekicker.height = KICKER_LOW;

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
								if (fabs(data.passdeg.raw.angle) < M_PI){
									if (turnAroundBall_for_pass(data, data.passdeg.raw.angle) == 0){
										//角度の閾値以内に入らなければ最初からカウントし直し
										freekick_flag = 0;
									}
									else{
										freekick_flag++;
									}
									if (freekick_flag == 2){
										hardware.kicker.power = KICKER_MIN_POWER;
										//hardware.kicker.power = KICKER_LOW_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}
								}
								else{

									if (turnAroundBall_for_pass(data, muAngle(data.position , data.goal.position) - data.position.angle) == 0){
										//角度の閾値以内に入らなければ最初からカウントし直し
										freekick_flag = 0;
									}
									else{
										freekick_flag++;
									}
									if (freekick_flag == 2){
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
                            if (data.position.y > 0.0) move(1.0,  M_PI/2.0, data.ball.angle);
                            else                       move(1.0, -M_PI/2.0, data.ball.angle);

                            //// 1.0秒経過したら次へ（元）
                            //if (now - last > 1000) {
                            //    last = now;
                            //    state++;
                            //}


                            // 1.0秒経過したら2秒待機して次へ（改良1）
                            if (now - last > 1500) {

                                // 停止して待機
                                stop();

                                //2秒経過したら次へ
                                if (now - last > 2000 ) {
                                    last = now;
                                    state++;
                                }

                            }

                            //// 3.0秒経過したら次へ
                            //if (now - last > 3000) {
                            //    last = now;
                            //    state++;
                            //}                                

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
                            //// 基準位置を計算
                            //double x = BETA_MY_FREEKICK_X;
                            //double y = BETA_MY_FREEKICK_Y;
                            //double angle = muAngle(alpha.ball.position, alpha.position);

                            //// ボールが自軍フィールド内
                            //if (data.formation == 3) {
                            //    x = BETA_MY_GOALKICK_X;
                            //    y = BETA_MY_GOALKICK_Y;
                            //    angle = muAngle(alpha.position, alpha.ball.position);
                            //}
                            //// ボールがパスエリア付近
                            //else if (data.formation == 2) {
                            //    x = BETA_MY_THROWIN_X;
                            //    y = BETA_MY_THROWIN_Y;
                            //    angle = muAngle(alpha.position, alpha.ball.position);
                            //}
                            //// ボールがタッチライン付近
                            //else if (data.formation == 1) {
                            //    x = BETA_MY_THROWIN_X;
                            //    y = BETA_MY_THROWIN_Y;
                            //    angle = muAngle(alpha.position, alpha.ball.position);
                            //}

                            //// 目標位置を計算
                            //double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                            //double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                            //double R = muAngle(data.position, data.ball.position);

                            // 軸を調整
                            //moveto(data, X, Y, R);

                            // 軸を調整
                            //move(2.0 * fabs(data.ball.angle), (data.ball.angle > 0.0) ? M_PI/2.0 : -M_PI/2.0, data.ball.angle);


                            // 軸を調整2
                            //printf("ball angle=%f",data.ball.angle);

                            // PD制御
                            const double P = 6.0, D = 20.0;
                            //double last = 0.0;//上の初期化に入れた
                            double sub = 0.0;
                            static double sway;
                            sub = fabs(data.ball.angle);
                            //printf("last=%f",ball_last);
                            sway = (P * sub) + (D * (sub - ball_last));
                            ball_last = sub;

                            //printf("sway=%f",sway);

                            move(sway, (data.ball.angle > 0.0) ? M_PI/2.0 : -M_PI/2.0, data.ball.angle);
                            

                            // ボールが動いたら次へ
                            if (checkMoveBall(data)) {
							//if (data.ball.distance > 0.0 && data.ball.speed.norm > 0.3) {
                                last = now;
                                state++;
                            }
                        }
                        // Step2: アプローチ
                        else if (state == 1) {
                            // ボールに向かう
                            //Position target;
                            //target.x     = data.ball.position.x;
                            //target.y     = data.ball.position.y;
                            //target.angle = muAngle(data.position, data.ball.position);
                            //moveto(data, target);
//                            move(0.5, data.ball.angle, data.ball.angle);
                            //軸調整続行する
                            
                            // PD制御 sway調整
                            const double P =10.0, D = 2.0;
                            double sub = 0.0;
                            static double sway;
                            sub = fabs(data.ball.angle);
                            sway = (P * sub) + (D * (sub - ball_last));
                            ball_last = sub;

                            move(sway, (data.ball.angle > 0.0) ? M_PI/2.0 : -M_PI/2.0, data.ball.angle);


                            // 0.7秒経過したら次へ
                            if (now - last > 700 || data.ball.distance < 0.8) {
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
// Behavior::posMyFreeKick(データ)
// フリーキックポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posMyFreeKick(Data &data)
{
    static Position lastBallPosition;

    // 初期化
    if (data.state == State::Init) {
        data.state = State::SetPlay::NotReady;
        posStart = muGetTickCount();
    }
    // ポジショニング中
    else {
        // フォーメーション選択
        const double threshold = 0.5;

		
		//// ボールが自軍フィールド内かつ、センターラインから3.5m以内
  //      if (data.ball.position.x < 0.0 && data.ball.position.x > -3.5) {
  //          if (muDistance(data.ball.position, lastBallPosition) > threshold) {
  //              lastBallPosition = data.ball.position;
  //              data.formation = 4;
  //          }
  //      }
	

		//// ボールが自軍フィールド内かつ、センターラインから3.5m外
  //      if (data.ball.position.x < 0.0 && data.ball.position.x < -3.5) {
  //          if (muDistance(data.ball.position, lastBallPosition) > threshold) {
  //              lastBallPosition = data.ball.position;
  //              data.formation = 3;
  //          }
		//}

        // ボールが自軍フィールド内
        if (data.ball.position.x < -1.5) {
            if (muDistance(data.ball.position, lastBallPosition) > threshold) {
                lastBallPosition = data.ball.position;
                data.formation = 3;
            }
        }
        // ボールがパスエリア付近
        else if (data.ball.position.x < -1.0) {
            if (muDistance(data.ball.position, lastBallPosition) > threshold) {
                lastBallPosition = data.ball.position;
                data.formation = 2;
            }
		}
        // ボールがタッチライン付近
        else if (fabs(data.ball.position.y) > FIELD_WIDTH/2.0 - 2.0) {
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

        if (now < 1000) {
            // AlphaとBetaの情報
            for (int i = 0; i < MAX_ROBOT_NUM; i++) {
                if (data.teammates[i].available) {
					if (data.teammates[i].role == data.team_nearestball_role) alpha = data.teammates[i];
					if (data.teammates[i].role == data.team_nearestball2nd_role)  beta = data.teammates[i];
                }
            }
        }

        // 制限時間内
        if (now < SETPLAY_TIME_INFINITE) {
            // ボールが見えない
			if (data.role == 0) {
				//if (home(data)) data.state = State::SetPlay::Ready;//moeko

				switch (data.role){
				case Role::Alpha:
					home(data);
					//moveto(data, 7.0, 5.0, 0.0, 0);
					break;
				case Role::Beta:
					home(data);
					//moveto(data, 7.0, -5.0, 0.0, 0);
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
                    double x = ALPHA_MY_FREEKICK_X;
                    double y = ALPHA_MY_FREEKICK_Y;
                    double angle = muAngle(data.ball.position, data.goal.position);
					
					//// ボールが自軍フィールド内かつ、センターラインから3.5m以内
                    if (data.formation == 4) {
                        x = ALPHA_MY_FREEKICK_X;
                        y = ALPHA_MY_FREEKICK_Y;
                        angle = muAngle(data.ball.position, data.goal.position);
					}

					// ボールが自軍フィールド内かつ、センターラインから3.5m外
                    if (data.formation == 3) {
                        x = ALPHA_MY_GOALKICK_X;
                        y = ALPHA_MY_GOALKICK_Y;
                        angle = muAngle(data.ball.position, data.goal.position);
                    }

                    //// ボールが自軍フィールド内
                    //if (data.formation == 3) {
                    //    x = ALPHA_MY_GOALKICK_X;
                    //    y = ALPHA_MY_GOALKICK_Y;
                    //    angle = muAngle(data.ball.position, data.goal.position);
                    //}
                    // ボールがパスエリア付近
                    else if (data.formation == 2) {
                        x = ALPHA_MY_THROWIN_X;
                        y = ALPHA_MY_THROWIN_Y;
                        angle = muAngle(data.ball.position, data.goal.position);
                    }
                    // ボールがタッチライン付近
                    else if (data.formation == 1) {
                        x = ALPHA_MY_THROWIN_X;
                        y = ALPHA_MY_THROWIN_Y;
                        angle = muAngle(data.ball.position, data.center.position);
                    }

                    // 目標位置を計算
                    double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                    double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                    double R = muAngle(data.position, data.ball.position);

                    // 目標位置に移動
                    if (moveto(data, X, Y, R, MOVE_AVOID_BALL|MOVE_AVOID_OBSTACLE)) data.state = State::SetPlay::Ready;
                }
                // Betaさん
				else if (data.role == 2) {
					if (data.ball.distance > 0.0){
						// 基準位置を計算
						double x = BETA_MY_FREEKICK_X;
						double y = BETA_MY_FREEKICK_Y;
						double angle = muAngle(alpha.ball.position, data.goal.position);
						// ボールが自軍フィールド内かつ、センターラインから3.5m以内
						if (data.formation == 4) {
							x = BETA_MY_FREEKICK_X;
							y = BETA_MY_FREEKICK_Y;
							angle = muAngle(data.ball.position, data.goal.position);
						}

						// ボールが自軍フィールド内かつ、センターラインから3.5m外
						if (data.formation == 3) {
							x = BETA_MY_GOALKICK_X;
							y = BETA_MY_GOALKICK_Y;
							angle = muAngle(data.ball.position, data.goal.position);
						}


						//// ボールが自軍フィールド内
						//if (alpha.formation == 3) {
						//    x = BETA_MY_GOALKICK_X;
						//    y = BETA_MY_GOALKICK_Y;
						//    angle = muAngle(alpha.ball.position, data.goal.position);
						//}
						// ボールがパスエリア付近
						else if (alpha.formation == 2) {
							x = BETA_MY_THROWIN_X;
							y = BETA_MY_THROWIN_Y;
							angle = muAngle(alpha.ball.position, data.goal.position);
						}
						// ボールがパスエリア付近
						else if (alpha.formation == 1) {
							x = BETA_MY_THROWIN_X;
							y = BETA_MY_THROWIN_Y;
							angle = muAngle(alpha.ball.position, data.center.position);
						}

						// 目標位置を計算
						double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
						double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
						double R = muAngle(data.position, data.ball.position);

						// 目標位置に移動
						if (moveto(data, X, Y, R, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
					}
					else{
						// 基準位置を計算
						double x = BETA_MY_FREEKICK_X;
						double y = BETA_MY_FREEKICK_Y;
						double angle = muAngle(alpha.ball.position, data.goal.position);
						// ボールが自軍フィールド内かつ、センターラインから3.5m以内
						if (data.formation == 4) {
							x = BETA_MY_FREEKICK_X;
							y = BETA_MY_FREEKICK_Y;
							angle = muAngle(alpha.ball.position, data.goal.position);
						}

						// ボールが自軍フィールド内かつ、センターラインから3.5m外
						if (data.formation == 3) {
							x = BETA_MY_GOALKICK_X;
							y = BETA_MY_GOALKICK_Y;
							angle = muAngle(alpha.ball.position, data.goal.position);
						}


						//// ボールが自軍フィールド内
						//if (alpha.formation == 3) {
						//    x = BETA_MY_GOALKICK_X;
						//    y = BETA_MY_GOALKICK_Y;
						//    angle = muAngle(alpha.ball.position, data.goal.position);
						//}
						// ボールがパスエリア付近
						else if (alpha.formation == 2) {
							x = BETA_MY_THROWIN_X;
							y = BETA_MY_THROWIN_Y;
							angle = muAngle(alpha.ball.position, data.goal.position);
						}
						// ボールがパスエリア付近
						else if (alpha.formation == 1) {
							x = BETA_MY_THROWIN_X;
							y = BETA_MY_THROWIN_Y;
							angle = muAngle(alpha.ball.position, data.center.position);
						}

						// 目標位置を計算
						double X = alpha.ball.position.x + x * cos(angle) - y * sin(angle);
						double Y = alpha.ball.position.y + x * sin(angle) + y * cos(angle);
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
            //// ボールが見えない
            //else {
            //    // ホームポジションに戻る
            //    if (home(data)) data.state = State::SetPlay::Ready;
            //}
        //}
			
		// 時間切れで停止
        else stop();
	}
}

// --------------------------------------------------------------------------
// Behavior::runOppFreeKick(データ)
// 相手フリーキック
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runOppFreeKick(Data &data)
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
				//ボールが動いたら感知してボールを取りに行く20180503//
                if (now > 3000) {
                    data.action = Action::InPlay;
                    data.state = State::SetPlay::ReStart;
                }
                /*if (checkNearestBall(data)){
					if (checkMoveBall(data)){
						data.action = Action::InPlay;
						data.state = State::SetPlay::ReStart;
					}
				}*/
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
// Behavior::posOppFreeKick(データ)
// 相手フリーキック時のポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posOppFreeKick(Data &data)
{
	static int ALPHA;
	static int BETA;

    // 初期化
    if (data.state == State::Init) {
        data.state = State::SetPlay::NotReady;
        posStart = muGetTickCount();
		ALPHA = data.team_nearestball_role;
		BETA = data.team_nearestball2nd_role;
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
                    double x = ALPHA_OPP_FREEKICK_X;
                    double y = ALPHA_OPP_FREEKICK_Y;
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
                    double x = BETA_OPP_FREEKICK_X;
                    double y = (data.ball.position.y > 0.0) ? BETA_OPP_FREEKICK_Y : -BETA_OPP_FREEKICK_Y;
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