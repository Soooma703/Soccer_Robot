#include "./setplay/setplay.h"
#include "../behavior/behavior.h"

// --------------------------------------------------------------------------
// Behavior::runDemo(データ)
// パス練習
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runDemo(Data &data)
{
	static int state;
	static double loss, last, ball_last, gotball, back_to_home;
	static int kickoff_flag;
	static int flag_count;

	// 初期化
	if (data.state == State::Init) {
		// 変数の初期化
		state = 0;
		loss = 0.0;
		last = muGetTickCount();
		ball_last = fabs(data.ball.angle);//前回のボール位置(angle) 
		data.state = State::SetPlay::NotReady;
		runStart = posStart = muGetTickCount();
	}
	// 実行中
	else {
		// 時間経過を測る
		double now = muGetTickCount() - runStart;

		// ①ポジショニングできていない時
		if (data.state == State::SetPlay::NotReady) {
			//ポジショニングする
			posDemo(data);
			loss = now;
		}
		// ②パスを受ける時
		else if (data.state == State::SetPlay::ReStart) {
			now -= loss;

			// パス受け Step2: アプローチ
			 if (state == 0) {
				// PD制御 sway調整
				const double P = 4.0, D = 2.0;  //ゲイン調整要必要！！
				double sub = 0.0;
				static double sway;
				sub = fabs(data.ball.angle);
				sway = (P * sub) + (D * (sub - ball_last));
				ball_last = sub;

				//MAGENTAの行動
				if (data.color == MAGENTA) {
					move(sway, (data.ball.angle > 0.0) ? M_PI / 2.0 : -M_PI / 2.0, data.ball.angle);


					// ボールを取ったら次へ
					if (data.haveBall == 1) {
						state = 1;
					}
					if (data.ball.angle > M_PI / 2.0 || data.ball.angle < -M_PI / 2.0)
					{
						// 振り向いて追いかける
						Position target;
						target.x = data.ball.position.x;
						target.y = data.ball.position.y;
						target.angle = muAngle(data.position, data.ball.position);
						moveto_forballget(data, target, 0);
						state = 1;
					}
				}
				//CYANの行動
				else{

					// ボールを取ったら次へ
					if (data.haveBall == 1) {
						state = 1;
					}

					//振り向く
					Position target;
					target.x = data.ball.position.x;
					target.y = data.ball.position.y;
					target.angle = muAngle(data.position, data.ball.position);
					//moveto_forballget(data, target, 0);
					moveto_forballget_avi(data, target.x, target.y, target.angle, 1.5, 0);
					//state = 1;
				}

			}
			else if (state == 1) {
				if (data.haveBall == 1) {
					/////MAGENTAの行動/////シュート/////
					if (data.color == MAGENTA) {
						//PlaySound(FILE_MODE3_SOUND, NULL, SND_ASYNC);
						Position target;
						target.x = data.position.x;
						target.y = data.position.y;
						target.angle = data.goal.angle;
						if (turnAroundBall_for_pass(data, target.angle) == 0) {
							flag_count = 0;
						}
						else {
							flag_count++;
						}
						if (flag_count == 3) {
							//シュートを決める
							hardware.kicker.power = KICKER_MID_POWER;
							// リスタート状態にする
							data.state = State::SetPlay::ReStart;
							last = now;
							state = 0;
						}
					}
					/////CYANの行動/////パス/////
					else {
						// グラウンダーパス
						data.hardware.variablekicker.height = KICKER_GROUNDER;
						//PlaySound(FILE_MODE3_SOUND, NULL, SND_ASYNC);

						// パス出し ボールに近づく
							//角度の閾値以内に5回入ったかを確認
							if (fabs(data.passdeg.raw.angle) < M_PI) {  //味方が周りにいる
								if (turnAroundBall_for_pass(data, data.passdeg.raw.angle) == 0) {
									//角度の閾値以内に入らなければ最初からカウントし直し
									flag_count = 0;
								}
								else {
									flag_count++;
								}

								if (flag_count == 3) {
									// パスを出す
									hardware.kicker.power = KICKER_MIN_POWER;
									state = 3;
								}
							}
					}
					
				}
				else {
					state = 0;
				}
			}

			else if (state == 3) {
				PlaySound(FILE_MODE3_SOUND, NULL, SND_ASYNC);
				data.state = State::Init;
				data.action = Action::Stop;
				// ホームポジションへ戻る
				//hardware.finger = FINGER_OPEN;
				//moveto(data, data.position.x, data.position.y, data.position.angle, MOVE_AVOID_OBSTACLE);
			

				if (data.haveBall == 0) {
					state = 2;
				}
			}
			else if (state == 4) {
				//if (muGetTickCount() - back_to_home > 3000.0)
					state = 5;
			}
			else if (state == 5) {

				// 待機
				data.state = State::SetPlay::Ready;
				state = 0;
			}
		}
		// ③シュートする時
		else if (data.state == State::SetPlay::Ready){
			//グラウンダーパス
			data.hardware.variablekicker.height = KICKER_MID;
			
			// シュート Step1: 向きを合わせる
			if (state == 0) {
				state = 1;
			}
			// シュート Step2: ボールに近づく
			else if (state == 1) {
				// ボールを持っていなかったらボールへ近づく
				if (data.haveBall == 0) {
					// ボールに向かって前進
					//move(0.4, 0, data.ball.angle);
					gotball = muGetTickCount();
				}
				else {
					// ボールを持っていたら
					//角度の閾値以内に2回入ったかを確認
					PlaySound(FILE_MODE4_SOUND, NULL, SND_ASYNC);
						if (turnAroundBall_for_pass(data, data.goal.angle) == 0) {
							//角度の閾値以内に入らなければ最初からカウントし直し
							flag_count = 0;
						}
						else {
							flag_count++;
						}
						if (flag_count == 2) {
							hardware.kicker.power = KICKER_MID_POWER;
							// リスタート状態にする
							data.state = State::SetPlay::ReStart;
							last = now;
							state = 0;
						}
					}
				}

			data.state = State::SetPlay::ReStart;
		}
	}
}

// --------------------------------------------------------------------------
// Behavior::posDemo(データ)
// キックオフポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posDemo(Data &data)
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

		//
		if (data.color == MAGENTA) {
			//ボールが見える場合
			if (data.ball.distance > 0.0) {
				// 目標位置を計算
				double X = 1.0;
				double Y = 1.0;
				double R = muAngle(data.position, data.ball.position);
				// 目標位置に移動
				if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE)) {
					data.state = State::SetPlay::ReStart;
				}
			}
			//ボールが見えない場合(センターサークル線上)
			else {
				PlaySound(FILE_MIENAI_SOUND, NULL, SND_ASYNC);
				double X = 1.0;
				double Y = 0.0;
				double R = muAngle(data.position, data.goal.position);
				moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE);

			}
		}
		// 自分がCYANチームの時
		else if (data.color == CYAN) {

			//ボールが見える場合
			if (data.ball.distance > 0.0) {
				// 目標位置を計算
				double X = 1.5;
				double Y = -1.5;
				double R = muAngle(data.position, data.ball.position);
				// 目標位置に移動
				if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE)) {
					data.state = State::SetPlay::ReStart;
				}
			}
			//ボールが見えない場合(センターサークル線上)
			else {
				PlaySound(FILE_MIENAI_SOUND, NULL, SND_ASYNC);
				double X = 1.0;
				double Y = -1.0;
				double R = muAngle(data.position, data.goal.position);
				moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE);
			}
		}
		else {
			printf("チームカラーが設定されていません");
		}

	}
}