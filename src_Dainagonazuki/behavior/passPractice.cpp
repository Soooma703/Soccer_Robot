#include "./setplay/setplay.h"
#include "../behavior/behavior.h"

// --------------------------------------------------------------------------
// Behavior::runPassPractice(データ)
// パス練習
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runPassPractice(Data &data)
{
	static int state;
	static double loss, last, ball_last, gotball, start_rest;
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

		// ①ポジショニングできていない時
		if (data.state == State::SetPlay::NotReady) {
			//ポジショニングする
			posPassPractice(data);
		}
		// ②パスを受ける時
		else if (data.state == State::SetPlay::ReStart) {
			// パス受け Step1: 準備
			if (state == 0) {
				// 軸を調整
				move(2.0 * fabs(data.ball.angle), (data.ball.angle > 0.0) ? M_PI / 2.0 : -M_PI / 2.0, data.ball.angle);

				// ボールが動いたら次へ
				if (checkMoveBall(data) || data.ball.distance < 0.5) {
					state = 1;
				}
				if (data.haveBall) {
					// 不覚にもボールを取ったらホームへ戻る
					state = 3;
				}
			}
			// パス受け Step2: アプローチ
			else if (state == 1) {
				// PD制御 sway調整
				const double P = 5.0, D = 2.0;  //ゲイン調整要必要！！
				double sub = 0.0;
				static double sway;
				sub = fabs(data.ball.angle);
				sway = (P * sub) + (D * (sub - ball_last));
				ball_last = sub;

				move(sway, (data.ball.angle > 0.0) ? M_PI / 2.0 : -M_PI / 2.0, data.ball.angle);

				// ボールが近づいたら次へ
				if (data.ball.distance < 0.8) {
					// ボールが近くなったら取りに行く
					PlaySound(FILE_MODE1_SOUND, NULL, SND_ASYNC);
					state = 2;
				}
				// ボールが後ろに行ったら次へ
				if (data.ball.angle > M_PI / 2.0 || data.ball.angle < -M_PI / 2.0)
				{
					PlaySound(FILE_MODE2_SOUND, NULL, SND_ASYNC);
					state = 2;
				}
			}
			else if (state == 2) {
				// ボールに向かって接近してボールを取る
				Position target;
				target.x = data.ball.position.x;
				target.y = data.ball.position.y;
				target.angle = muAngle(data.position, data.ball.position);
				moveto_forballget(data, target, 0);

				// ボールを取ったら次へ
				if (data.haveBall) {
					PlaySound(FILE_MODE3_SOUND, NULL, SND_ASYNC);
					state = 3;
				}
			}
			else if (state == 3) {
				// ホームポジションへ戻る
				hardware.finger = FINGER_OPEN;
				// (戻らないことがある！！)
				int ret = moveto(data, 2.0f, 1.0f, - M_PI / 2.0, MOVE_AVOID_OBSTACLE);

				// ホームポジションへ戻ったら次へ
				if (ret == 1) {
					PlaySound(FILE_MODE4_SOUND, NULL, SND_ASYNC);
					start_rest = muGetTickCount();
					state = 4;
				}

				// ボールが離れたら戻る
				if (data.haveBall == 0) {
					state = 2;
				}
			}
			else if (state == 4) {
				// 一呼吸
				if (muGetTickCount() - start_rest > 500.0)
					state = 5;

				if (data.haveBall == 0) {
					state = 2;
				}
			}
			else if (state == 5) {
				// パス出しへ移行
				data.state = State::SetPlay::Ready;
				state = 0;
			}
		}
		// ③パスを出す時
		else { // if (data.state == State::SetPlay::Ready)
			// グラウンダーパス
			data.hardware.variablekicker.height = KICKER_GROUNDER;

			// パス出し 向きを合わせる
			if (state == 0) {
				if (data.haveBall == 0) {
					// ボールに向かって前進
					move(0.4, 0, data.ball.angle);
					gotball = muGetTickCount();
					flag_count = 0;
				}
				if (data.haveBall == 1)
					state = 1;
			}
			// パス出し ボールに近づく
			else if (state == 1) {
				// ボールを持っていなかったらボールへ近づく
				//角度の閾値以内に5回入ったかを確認
				if (fabs(data.passdeg.raw.angle) < M_PI) {  //味方が周りにいる
					if (turnAroundBall_for_pass(data, data.passdeg.raw.angle) == 0) {
						//角度の閾値以内に入らなければ最初からカウントし直し
						flag_count = 0;
					}
					else {
						flag_count++;
					}

					if (flag_count == 5) {
						// パスを出す
						hardware.kicker.power = KICKER_MIN_POWER;
						state = 2;
						start_rest = muGetTickCount();
					}
				}
			}
			else if (state == 2) {
				// 一呼吸
				if (muGetTickCount() - start_rest > 1000.0)
					state = 3;
				}
			else if (state == 3) {
				// パス受けに移行する
				data.state = State::SetPlay::ReStart;
				state = 0;
			}
		}
	}
	data.passpractice_state = state;
}

// --------------------------------------------------------------------------
// Behavior::posMyKickOff(データ)
// キックオフポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posPassPractice(Data &data)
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

			if (data.color == MAGENTA) {
				//ボールが見える場合
				if (data.ball.distance > 0.0) {
					// 目標位置を計算
					double X = data.ball.position.x + 0.0;
					double Y = data.ball.position.y + 1.0;
					double R = muAngle(data.position, data.ball.position);
					// 目標位置に移動
					if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE)) {
						data.state = State::SetPlay::Ready;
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
			else if(data.color == CYAN) {
				
				//ボールが見える場合
				if (data.ball.distance > 0.0) {
					// 目標位置を計算
					double X = data.ball.position.x + ALPHA_MY_KICKOFF_X;
					double Y = data.ball.position.y + ALPHA_MY_KICKOFF_Y;
					double R = muAngle(data.position, data.ball.position);
					// 目標位置に移動
					if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE)) {
						data.state = State::SetPlay::Ready;
					}
				}
				//ボールが見えない場合(センターサークル線上)
				else {
					double X = 1.0;
					double Y = 0.0;
					double R = muAngle(data.position, data.goal.position);
					moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE);

				}
			}
			else {
				printf("チームカラーが設定されていません");
			}
			
	}
}