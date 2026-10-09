#include "./setplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::runMyCornerKick(データ)
// コーナーキック
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runMyCornerKick(Data &data)
{
    static int state, cornerkick_flag;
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
                posMyCornerKick(data);
                loss = now;
            }
            // ポジショニングできた
            else {
                // Alphaさん
				if (data.role == ALPHA) {
					// グラウンダーパス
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
							else{
								// 時間経過を測る
								double pass_now = muGetTickCount() - runStart;

								if (pass_now > DELAY_TIME){
									if (turnAroundBall_for_pass(data, muAngle(data.position.x, data.position.y, 6.0, (data.position.y > 0) ? 3.0 : -3.0, 0.0) - data.position.angle) == 0){
										hardware.kicker.power = KICKER_MIN_POWER;
										//hardware.kicker.power = KICKER_LOW_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}
								}

								if (fabs(data.passdeg.raw.angle) < M_PI){
									if (turnAroundBall_for_pass(data, data.passdeg.raw.angle) == 0){
										//角度の閾値以内に入らなければ最初からカウントし直し
										cornerkick_flag = 0;
									}
									else{
										cornerkick_flag++;
									}
									if (cornerkick_flag == 2){
										hardware.kicker.power = KICKER_MIN_POWER;
										//hardware.kicker.power = KICKER_LOW_POWER;
										// リスタート状態にする
										data.state = State::SetPlay::ReStart;
										last = now;
										state++;
									}
								}
								else{

									if (turnAroundBall_for_pass(data, muAngle(data.position.x, data.position.y, 6.0, (data.position.y > 0) ? 3.0 : -3.0, 0.0) - data.position.angle) == 0){
										//角度の閾値以内に入らなければ最初からカウントし直し
										cornerkick_flag = 0;
									}
									else{
										cornerkick_flag++;
									}
									if (cornerkick_flag == 2){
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

                            //// 2.5秒経過したら次へ
                            //if (now - last > 2500) {
                            //    last = now;
                            //    state++;
                            //}                                
                        }
                        // Step4: 終了
                        else {
                            // インプレイ
                            data.action = Action::InPlay;
                            data.state = State::SetPlay::ReStart;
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
                            move(2.0 * fabs(data.ball.angle), (data.ball.angle > 0.0) ? M_PI/2.0 : -M_PI/2.0, data.ball.angle);

                            // ボールが動いたら次へ (Alphaからパス信号を受けたら次へ)
                            if (checkMoveBall(data)) {
                                last = now;
                                state++;
                            }
                        }
                        // Step2: アプローチ
                        else if (state == 1) {
                            
                            // PD制御 sway調整
                            const double P = 8.0, D = 30.0;
                            double sub = 0.0;
                            static double sway;
                            sub = fabs(data.ball.angle);
                            sway = (P * sub) + (D * (sub - ball_last));
                            ball_last = sub;

                            move(sway, (data.ball.angle > 0.0) ? M_PI/2.0 : -M_PI/2.0, data.ball.angle);

                            // 0.7秒経過したら次へ
                            if (now - last > 2000 ) {
                                last = now;
                                state++;
                            }
                        }
                        // Step3: 終了
                        else {
                            // インプレイ
                            data.action = Action::InPlay;
                            data.state = State::SetPlay::ReStart;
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
// Behavior::posMyCornerKick(データ)
// コーナーキックポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posMyCornerKick(Data &data)
{
    Position penalty_minus(6.0, 3.0);
	Position penalty_plus (6.0,  -3.0);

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
                if (data.teammates[i].role == data.team_nearestball2nd_role)  beta  = data.teammates[i];
            }
        }

        // 時間経過を測る
        double now = muGetTickCount() - posStart;

        // 制限時間内
        if (now < SETPLAY_TIME_INFINITE) {
            // ボールが見えない時は探索しに行く
			
			//ボールがみえていないとき
			if (data.role == 0){
					switch (data.role){
					case Role::Alpha:
						//moveto(data, 2.0, 2.0, 0.0, 0);
						moveto(data, 7.0, 5.0, 0.0, 0);
						break;
					case Role::Beta:
						//moveto(data, 2.0, -2.0, 0.0, 0);
						moveto(data, 7.0, -5.0, 0.0, 0);
						break;
					default:
						home(data);
						break;
					}
			}


            //自分がもっともボールに近いとき
			else if (data.role == 1) {
                    // 基準位置を計算
                    double x = ALPHA_MY_CORNERKICK_X;
                    double y = ALPHA_MY_CORNERKICK_Y;
					double angle = muAngle(data.ball.position, (alpha.ball.position.y > 0.0) ? penalty_plus : penalty_minus);

                    // 目標位置を計算
                    double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                    double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                    double R = muAngle(data.position, data.ball.position);

                    // 目標位置に移動
                    if (moveto(data, X, Y, R, MOVE_AVOID_BALL|MOVE_AVOID_OBSTACLE)) data.state = State::SetPlay::Ready;
			}
            //自分が2番目にボールに近いとき
            else if (data.role == 2) {
					if (data.ball.distance > 0.0){
						// 基準位置を計算
						double x = BETA_MY_CORNERKICK_X;
						double y = BETA_MY_CORNERKICK_Y;
						double angle = muAngle(data.ball.position, (data.ball.position.y > 0.0) ? penalty_plus : penalty_minus);

						// 目標位置を計算
						double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
						double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
						double R = muAngle(data.position, data.ball.position);
						// 目標位置に移動
						if (moveto(data, X, Y, R, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
					}
					else
					{
						// 目標位置を計算
						double X = alpha.position.x + BETA_MY_CORNERKICK_X;
						double Y = alpha.position.y + BETA_MY_CORNERKICK_Y;
						double R = 0.0;

						// 目標位置に移動
						moveto(data, X, Y, R, MOVE_AVOID_MY_SETPLAY);
					}
                }
          //3 or 4 or 5番目にボールに近いとき
          else {
                    // ホームポジションに戻る
                    if (home(data, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
                }
            }

        // 時間切れで停止
        else stop();
    }
}

// --------------------------------------------------------------------------
// Behavior::runOppCornerKick(データ)
// 相手コーナーキック
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runOppCornerKick(Data &data)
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
// Behavior::posOppCornerKick(データ)
// 相手コーナーキック時のポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posOppCornerKick(Data &data)
{
    printf("Position Opp Free Kick    \n");

    // 初期化
    if (data.state == State::Init) {
        data.state = State::SetPlay::NotReady;
        posStart = muGetTickCount();
		static int ALPHA;
		static int BETA;
    }
    // ポジショニング中
    else {
        // 時間経過を測る
        double now = muGetTickCount() - posStart;

        // 制限時間内
        if (now < SETPLAY_TIME_INFINITE) {
            // ボールが見えていないとき探しにいく
			if (data.role == 0){
				switch (data.role){
				case Role::Alpha:
					moveto(data, -5.5, 5.0, 0.0, 0);
					break;
				case Role::Beta:
					moveto(data, -5.5, -5.0, 0.0, 0);
					break;
				default:
					home(data);
					break;
				}
			}
            //if (data.ball.distance > 0.0) {
            
			//自分がもっともボールに近いとき
            else if (data.role == 1) {
                    // 基準位置を計算
                    double x = ALPHA_OPP_CORNERKICK_X;
                    double y = ALPHA_OPP_CORNERKICK_Y;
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
                    double x = BETA_OPP_CORNERKICK_X;
                    double y = (data.ball.position.y > 0.0) ? BETA_OPP_CORNERKICK_Y : -BETA_OPP_CORNERKICK_Y;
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