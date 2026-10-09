#include "./setplay/setplay.h"
#include "../behavior/behavior.h"

// --------------------------------------------------------------------------
// Behavior::runGameFUro(データ)
// パス練習
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::runGameFuroOffence(Data &data)
{
	static int state;
	static int flag_count;

	// 初期化
	if (data.state == State::Init) {
		// 変数の初期化
		state = 0;
		data.state = State::SetPlay::NotReady;
	}
	// 実行中
	else {
		// ①ポジショニングできていない時
		if (data.state == State::SetPlay::NotReady) {
			//ポジショニングする
			posGameFuroOffence(data);
		}
		// 試合開始
		else // if (data.state == State::SetPlay::Ready) 
		{
			if (state == 13) {
				// 3秒待ちでstateクリア
			}
			else {

				//  キックオフは人間からパス
				if (data.haveBall) {
					//　HaveBallの時

					if (state == 10){
						// パス
						// グラウンダーパス
						data.hardware.variablekicker.height = KICKER_GROUNDER;

						// ボールを持っていなかったらボールへ近づく
						//角度の閾値以内に2回入ったかを確認
						if (fabs(data.passdeg.raw.angle) < M_PI) {  //味方が周りにいる
							if (turnAroundBall_for_pass(data, data.passdeg.raw.angle) == 0) {
								//角度の閾値以内に入らなければ最初からカウントし直し
								flag_count = 0;
							}
							else {
								flag_count++;
							}
							if (flag_count == 2) {
								// パスを出す
								hardware.kicker.power = KICKER_MIN_POWER;
								state = 13;
							}
						}
					}
					else if (state == 11) {
						// シュート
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
							state = 13;
						}
					}
					else {

						//シュートポイント
						double X = 2.0;
						double Y = 0.0;
						double R = data.goal.angle;

						// シュートポイントまでと自位置の間に障害物があるか
						bool flag = false;
						for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
							if (data.obstacles[j].distance > 0.0) {
								// 障害物の角度
								double angle_obs2me = muAngle(data.position.x, data.position.y, data.obstacles[j].position.x, data.obstacles[j].position.y);
								double angle_tgt2me = muAngle(data.position.x, data.position.y, X, Y);
								double angle_bw_tgt2obs = angle_tgt2me - angle_obs2me;
								if (fabs(angle_bw_tgt2obs) < 10.0f * DEG_TO_RAD)
									flag = true;
							}
						}

						if (flag == true) {
							// 障害物がある
							state = 10; //パス体制
						}
						else {
							// 障害物がないのでシュートポイントに移動
							if (moveto(data, X, Y, R, MOVE_AVOID_OBSTACLE)) {
								// 移動できたら
								state = 11; // シュート体制
							}
						}
					}
				}
				else //　HaveBallじゃない時 
				{
					if (data.ball.distance > 0.0f) //　ボールが見える
					{
						//　　　自分のほうがボールが近い（味方がいない）が難しいので角度にした
						if (fabs(data.ball.angle - data.passdeg.raw.angle) < 30.0f * DEG_TO_RAD) {
							// 味方とボールの角度が30度以上ついた
							// ボールゲット
							Position target;
							target.x = data.ball.position.x;
							target.y = data.ball.position.y;
							target.angle = muAngle(data.position, data.ball.position);
							moveto_forballget(data, target, 0);
						}
						else
						{
							// 味方とボールの角度が30度以下
							// ボールの方を向いて静止
							double X = data.position.x;
							double Y = data.position.y;
							double R = muAngle(data.position, data.ball.position);
							// 目標位置に移動
							moveto(data, X, Y, R);
						}
					}
					else //　　ボールが見えない
					{
						// オブスタクルのない象限の中心に移動
						bool flag = false;
						for (int i = 0; i <= 1; i++) {
							for (int j = 0; j <= 1; j++) {
								if (flag == false) {
									bool obs_exist = false;
									double coat_min_x = 0.0;
									double coat_max_x = 4.0;
									double coat_width = coat_max_x - coat_min_x;
									double coat_min_y = -3.0;
									double coat_max_y = 3.0;
									double coat_height = coat_max_y - coat_min_y;
									double xmin = (coat_width) / 2 * i + coat_min_x;
									double xmax = (coat_width) / 2 * (i + 1) + coat_min_x;
									double ymin = (coat_height) / 2 * i + coat_min_y;
									double ymax = (coat_height) / 2 * (i + 1) + coat_min_y;
									for (int k = 0; k < MAX_OBSTACLE_NUM; k++) {
										if (data.obstacles[k].distance > 0.0) {
											if (xmin < data.obstacles[k].position.x && data.obstacles[k].position.x < xmax &&
												ymin < data.obstacles[k].position.y && data.obstacles[k].position.y < ymax)
												obs_exist = true;
										}
									}
									if (obs_exist == false) {
										flag = true;
										Position target;
										target.x = (xmin + xmax) / 2.0;
										target.y = (ymin + ymax) / 2.0;
										target.angle = muAngle(data.position.x, data.position.y, target.x, target.y);
										// 目標位置に移動
										moveto(data, target);
									}
								}
							}
						}

						if (flag == false) {
							// オブスタクルのない象限がなかった
							// 何もしない
						}
					}
				}
			}
		}
	
	}
}

// --------------------------------------------------------------------------
// Behavior::posGameFuro(データ)
// キックオフポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posGameFuroOffence(Data &data)
{
	// 初期化
	if (data.state == State::Init) {
		data.state = State::SetPlay::NotReady;
	}
	// ポジショニング中
	else {
		// 目標位置を計算
		double X = 1.0;
		double Y = 2.0;
		double R = muAngle(data.position, data.ball.position);
		// 目標位置に移動
		if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE)) {
			data.state = State::SetPlay::Ready;
		}
	}
}

void Behavior::runGameFuroDefence(Data &data)
{
	static int state;

	// 初期化
	if (data.state == State::Init) {
		// 変数の初期化
		state = 0;
		data.state = State::SetPlay::NotReady;
	}
	// 実行中
	else {
		// ①ポジショニングできていない時
		if (data.state == State::SetPlay::NotReady) {
			//ポジショニングする
			posGameFuroOffence(data);
		}
		// 試合開始
		else // if (data.state == State::SetPlay::Ready) 
		{
			if (data.haveBall)
			{
				// なにもしない
			}
			else
			{
				// ボールの周囲1m以内に障害物がなければボールゲット
				bool flag = false;
				for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
					if (data.obstacles[j].distance > 0.0) {
						// 目標位置と障害物との距離
						double distance = muDistance(data.obstacles[j].position.x, data.obstacles[j].position.y, data.ball.position.x, data.ball.position.y);
						if (distance < 1.0f)
							flag = true;
					}
				}

				if (flag == false) {
					// ボールの周囲1m以内に障害物がなければボールゲット
					Position target;
					target.x = data.ball.position.x;
					target.y = data.ball.position.y;
					target.angle = muAngle(data.position, data.ball.position);
					moveto_forballget(data, target, 0);
				}
				else
				{
					if (data.ball.distance > 0.0f)
					{
						// ボールが見える時
						// ボールとゴールの中心の中間地点に移動（ボール方向を向く）
						Position target;
						target.x = data.ball.position.x + ((4.0 - data.ball.position.x) / 2);
						target.y = data.ball.position.y + ((0.0 - data.ball.position.y) / 2);
						target.angle = muAngle(data.position, data.ball.position);
						moveto(data, target, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE);
					}
					else
					{
						// ボールが見えないとき
						// 何もしない
					}
				}
			}
		}

	}
}

// --------------------------------------------------------------------------
// Behavior::posGameFuro(データ)
// キックオフポジショニング
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::posGameFuroDefence(Data &data)
{
	// 初期化
	if (data.state == State::Init) {
		data.state = State::SetPlay::NotReady;
	}
	// ポジショニング中
	else {
		// 目標位置を計算
		double X = 1.0;
		double Y = 1.0;
		double R = muAngle(data.position, data.ball.position);
		// 目標位置に移動
		if (moveto(data, X, Y, R, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE)) {
			data.state = State::SetPlay::Ready;
		}
	}
}