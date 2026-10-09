#include "./defence.h"

// シュート、パスを塞ぐDF関数
Position TargetShootline(Data &data);
Position TargetPassline(Data &data);
// 敵のハブボール検知
int OppHaveBall(Data &data);

// 関数内パラメータ
int block_pattern = 1; // 1：最近傍のシュートラインに位置取り　2：最近傍のパスラインに位置取り
float radius_delta = 3.0; // δがキープする円の半径
float radius_delta_max = 5.5; // δが移動できる最大半径
float radius_gamma = 5.5; // γがキープする円の半径


// --------------------------------------------------------------------------
// Behavior::defence(データ)
// DF(ディフェンス)の行動
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::defence_default(Data &data)
{
	int num = 0;

	// 仲間（自分以外）を数える
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].role != Role::Goalie && data.teammates[i].available) num++;
	}

	// ボールが見えない
	if (data.ball.distance < 0.0) {
		// 目標位置を計算
		Position target;
		switch (data.role) {
		case Role::Gamma:
			target.x = GAMMA_DEFENCE_X;
			target.y = GAMMA_DEFENCE_Y;
			break;
		default:
			target.x = DELTA_DEFENCE_X;
			target.y = DELTA_DEFENCE_Y;
			break;
		}

		if (num < 3){
			target.x = DELTA_DEFENCE_X;
			target.y = DELTA_DEFENCE_Y;
		}

		// 回避フラグ
		//int flag = MOVE_AVOID_OBSTACLE|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;
		int flag = MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

		// 移動
		moveto(data, target, flag);
	}
	// ボール見えた
	else {
		int ball_is_free = 0;

		// ボールが自軍側フィールドにある
		if (data.ball.position.x < -1.0) {
			// 周りに味方がいなければボールはフリー
			if (!checkTeamNearBall(data, 5.0, 2.0)) ball_is_free = 1;
		}
		for (int i = 1; i < MAX_ROBOT_NUM; i++) {
			// 共有メモリを開く
			//Data *data = (Data*)MapViewOfFile(teammates[i], FILE_MAP_ALL_ACCESS, 0, 0, 0);
			// パスを受け取る人が受け取ることの出来る確率(ボールを持っていない人)
			if (data.teammates[i].haveBall) {
				ball_is_free = 0;
			}
		}

		// ボールがフリーなら
		if (ball_is_free) {
			// ディフェンスが2台
			if (num > 2) {
				// ボールがコーナー付近にある
				if (data.ball.position.x < -6.0 && fabs(data.ball.position.y) > 3.0) {
					// 予測ゲイン
					const double t = 0.1;

					// 目標地点
					Position target;
					target.x = data.ball.position.x + data.ball.speed.x * t;
					target.y = data.ball.position.y + data.ball.speed.y * t;
					target.angle = muAngle(data.position, data.ball.position);

					// ボールが左側にある
					if (data.ball.position.y > 0.0) {
						// ロールがDelta
						if (data.role == Role::Delta) {
							// エリア制限
							target.y = 0.0;
							target.x = -6.0;
						}
					}
					// ボールが右側にある
					else {
						// ロールがGamma
						if (data.role == Role::Gamma) {
							// エリア制限
							target.y = 0.0;
							target.x = -6.0;
						}
					}

					// 回避フラグ
					int flag = MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

					// 目標位置に移動
					moveto(data, target, flag);
				}
				// コーナー以外
				else {
					// ボールゲット
					ballGet(data);
					//ballGet_Side(data);   //2017/05/05 武村変更
				}
			}
			// ディフェンスが1台以下
			else {
				// ボールゲット
				ballGet(data);
				//ballGet_Side(data);	 //2017/05/05 武村変更
			}
		}
		// 通常時
		else {
			// 目標位置を計算
			Position target;
			switch (data.role) {
			case Role::Gamma:
				target.x = GAMMA_DEFENCE_X;
				target.y = GAMMA_DEFENCE_Y;
				break;
			default:
				target.x = DELTA_DEFENCE_X;
				target.y = DELTA_DEFENCE_Y;
				break;
			}

			if (num < 3){
				target.x = DELTA_DEFENCE_X;
				target.y = DELTA_DEFENCE_Y;
			}

			// 回避フラグ
			//int flag = MOVE_AVOID_OBSTACLE|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;
			int flag = MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

			// 移動
			moveto(data, target, flag);
			//double x, y, angle;

			//// 仲間の数に応じたディフェンス位置
			//switch (num) {
			//    // Alpha + Beta
			//    case 1:
			//        x = DELTA_DEFENCE_X;
			//        y = DELTA_DEFENCE_Y;
			//        break;

			//    // Alpha + Beta + Gamma
			//    case 2:
			//        switch (data.role) {
			//            case Role::Beta:
			//                x = GAMMA_DEFENCE_X;
			//                y = GAMMA_DEFENCE_Y;
			//                break;
			//            default:
			//                x = DELTA_DEFENCE_X;
			//                y = DELTA_DEFENCE_Y;
			//                break;
			//        }
			//        break;

			//    // Alpha + Beta + Gamma + Delta
			//    default:
			//        switch (data.role) {
			//            case Role::Beta:
			//                x = BETA_DEFENCE_X;
			//                y = BETA_DEFENCE_Y;
			//                break;
			//            case Role::Gamma:
			//                x = DELTA_DEFENCE_X + 2;
			//                y = DELTA_DEFENCE_Y;// + 0.5;
			//                break;
			//            default:
			//                x = DELTA_DEFENCE_X;
			//                y = DELTA_DEFENCE_Y;// - 0.5;
			//                break;
			//        }
			//        break;
			//}

			//// 予測ゲイン
			//const double t = 0.1;

			//// ボール予測
			//Position ball;
			//ball.x = data.ball.position.x + t * data.ball.speed.x;
			//ball.y = data.ball.position.y + t * data.ball.speed.y;

			//// ゴール中心座標に変換
			//x -= data.myGoal.position.x;
			//y -= data.myGoal.position.y;
			//angle = muAngle(data.myGoal.position, ball);

			//// 目標位置を計算
			//Position target;
			//target.x = data.myGoal.position.x + x * cos(angle) - y * sin(angle);
			//target.y = data.myGoal.position.y + x * sin(angle) + y * cos(angle);
			//target.angle = muAngle(data.position, data.ball.position);

			//// ディフェンスが2台
			//if (num > 2) {
			//    // ボールがコーナー付近にある
			//    if (data.ball.position.x < -6.0 && fabs(data.ball.position.y) > 3.0) {
			//        // ボールが左側にある
			//        if (data.ball.position.y > 0.0) {
			//            // ロールがDelta
			//            if (data.role == Role::Delta) {
			//                // エリア制限
			//                target.y =  0.0;
			//                target.x = -6.0;
			//            }
			//        }
			//        // ボールが右側にある
			//        else {
			//            // ロールがGamma
			//            if (data.role == Role::Gamma) {
			//                // エリア制限
			//                target.y =  0.0;
			//                target.x = -6.0;
			//            }
			//        }
			//    }
			//}

			//// 回避フラグ
			//int flag = MOVE_AVOID_OBSTACLE|MOVE_AVOID_BALL_1M|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;

			//// 移動
			//moveto(data, target, flag);
		}
	}
}




// --------------------------------------------------------------------------
// Behavior::blockDefence(データ)
// シュート、パスラインを塞ぐDF(ディフェンス)の行動 2016世界大会ver
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::blockDefence(Data &data){
	int num = 0;

	// 仲間（自分以外）を数える
	// // NBUのIDは除く
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].role != Role::Goalie && data.teammates[i].id != 6 && data.teammates[i].available) num++;
	}

	num = 3; // DFテスト用


	/*/ 敵ハブボール検知テスト
	int haveball = OppHaveBall(data);
	if (haveball != 999){
	printf("x : %f,  y : %f\n", (float)data.obstacles[haveball].position.x, (float)data.obstacles[haveball].position.y);
	}
	else{
	printf("誰も持ってないで！\n");
	}//*/

	// 敵が自陣にいるか探索（ボールが見えなくても敵が自陣にいたらラインを塞ぐポジショニング）
	int opp_flag = 0;
	for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
		if (data.obstacles[j].distance > 0.0 && !data.obstacles[j].teammate) {
			// 敵が自陣にいた場合のみ
			if (data.obstacles[j].position.x < -1.0){
				opp_flag = 1;
				break;
			}
		}
	}

	// ボールが見えないかつ敵が自陣にいない
	if (data.ball.distance < 0.0 && !opp_flag) {
		// 目標位置を計算
		Position target;
		switch (data.role) {
		case Role::Gamma:
			target.x = -9.0 + radius_gamma; //GAMMA_DEFENCE_X;
			target.y = 0.0; //GAMMA_DEFENCE_Y;
			break;
		default:
			target.x = radius_delta - 9.0; //DELTA_DEFENCE_X;
			target.y = 0.0;
			break;
		}

		if (num < 3){
			target.x = radius_delta - 9.0; //DELTA_DEFENCE_X;
			target.y = 0.0; //DELTA_DEFENCE_Y;
		}

		// 回避フラグ
		int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;
		//int flag = MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;

		// 移動
		moveto(data, target, flag);
	}
	// ボール見えた、又は敵が自陣にいる
	else {
		int not_myball = 1;

		// 敵陣で誰かがハブボールならマイボール
		if (data.ball.position.x > 0.0) {
			for (int i = 1; i < MAX_ROBOT_NUM; i++) {
				if (data.teammates[i].haveBall) {
					not_myball = 0;
				}
			}
		}

		// ボールがマイボールでないなら
		if (not_myball) {
			// ゴール-ボール間の角度、距離
			float angle_goal2ball = muAngle(data.myGoal.position, data.ball.position);
			float distance_goal2ball = muDistance(data.myGoal.position, data.ball.position);

			// ディフェンスが2台
			if (num > 2) {
				// ロールがδの場合
				if (data.role == Role::Delta) {
					// ボールが見えてる
					if (data.ball.distance >= 0.0) {
						// ボールが移動範囲より遠い場合
						if (distance_goal2ball > radius_delta_max) {
							// 予測ゲイン
							const double t = 0.1;

							// 目標地点
							Position target;
							target.x = radius_delta*cos(angle_goal2ball) - 9.0 + data.ball.speed.x * t;
							target.y = radius_delta*sin(angle_goal2ball) + data.ball.speed.y * t;
							target.angle = muAngle(data.position, data.ball.position);

							// 回避フラグ
							int flag = MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

							// 目標位置に移動
							moveto(data, target, flag);
						}
						// 移動範囲の最大半径からデフォルトの移動半径まで
						else if (distance_goal2ball > radius_delta && distance_goal2ball <= radius_delta_max){
							// 自分がボールに一番近ければボールゲット
							if (checkNearestBall(data)) ballGet(data);
							else {
								// 予測ゲイン
								const double t = 0.1;

								// 目標地点
								Position target;
								target.x = radius_delta*cos(angle_goal2ball) - 9.0 + data.ball.speed.x * t;
								target.y = radius_delta*sin(angle_goal2ball) + data.ball.speed.y * t;
								target.angle = muAngle(data.position, data.ball.position);

								// 回避フラグ
								int flag = MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

								// 目標位置に移動
								moveto(data, target, flag);
							}
						}
						else {
							ballGet(data);
						}
					}
					// ボールが見えてない
					else {
						// 目標地点
						Position target;
						target.x = radius_delta - 9.0;
						target.y = 0.0;

						// 回避フラグ
						int flag = MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

						// 目標位置に移動
						moveto(data, target, flag);
					}
				}
				// ロールがδ以外
				else {
					// ボールが自陣にあって明らかにフリーならボールゲット
					int ballget_flag = 0;
					if (data.ball.distance > 0.0 && data.ball.position.x < -1.0) {
						ballget_flag = 1;
						// 敵がボールの近くにいるか
						for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
							if (data.obstacles[j].distance > 0.0 && !data.obstacles[j].teammate) {
								// 敵とボールの距離が3m以内　もしくは　敵の方が自分よりボールに近い時
								// （敵ボール間が3m以上　かつ　自分の方がボールに近い時ボールゲット）
								if (muDistance(data.ball.position, data.obstacles[j].position) < 3.0 || muDistance(data.ball.position, data.obstacles[j].position) < data.ball.distance) {
									ballget_flag = 0;
									break;
								}
							}
						}
						// 敵が近くにいてもボールが近ければボールゲット
						if (data.ball.distance < 1.5) ballget_flag = 1;

						// 自分がボールに一番近いか（δは除外）
						for (int i = 0; i < MAX_ROBOT_NUM; i++) {
							if (data.teammates[i].role != Role::Delta && data.teammates[i].available) {
                                if (data.ball.distance > data.teammates[i].ball.distance) {
                                    ballget_flag = 0;
                                    break;
                                }
							}
						}
					}
					if (ballget_flag) {
						ballGet(data);
					}

					// 明らかにフリーでない場合
					else {
						if (block_pattern == 1) {
							// 敵が自陣にいれば
							if (opp_flag) {
								// 最近傍のシュートラインに位置どる
								Position target = TargetShootline(data);

								// 回避フラグ
								int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;
								// 目標位置に移動
								moveto(data, target, flag);
							}
							// 敵が自陣にいない場合
							else {
								// ボールが自陣にあればホームポジションへ
								if (data.ball.distance >= 0.0 && data.ball.position.x < -1.0) {
									// 目標地点
									Position target;
								    target.x = -9.0 + radius_gamma;
								    target.y = 0.0;
								    target.angle = muAngle(data.position, data.ball.position);

									// 回避フラグ
									int flag = MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

									// 目標位置に移動
									moveto(data, target, flag);
								}
								// ボールが自陣になければボールとの直線状に位置する（δと同じ動き）
								else {
									// ボールが見えてる
									if (data.ball.distance >= 0.0) {
										// ボールが移動範囲より遠い場合
										if (distance_goal2ball > radius_gamma) {
											// 予測ゲイン
											const double t = 0.1;

											// 目標地点
											Position target;
											target.x = radius_gamma*cos(angle_goal2ball) - 9.0 + data.ball.speed.x * t;
											target.y = radius_gamma*sin(angle_goal2ball) + data.ball.speed.y * t;
											target.angle = muAngle(data.position, data.ball.position);

											// 回避フラグ
											int flag = MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

											// 目標位置に移動
											moveto(data, target, flag);
										}
										//else {
										//ballGet(data);
										//}
									}
									// ボールが見えてない
									else {
										// 目標地点
										Position target;
										target.x = radius_gamma - 9.0;
										target.y = 0.0;

										// 回避フラグ
										int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

										// 目標位置に移動
										moveto(data, target, flag);
									}
								}

								// ボールが自陣になければ元の位置に戻る
								/*else {
								// 目標地点
								Position target;
								target.x = -4,5;
								target.y = 0.0;

								// 回避フラグ
								int flag = MOVE_AVOID_OBSTACLE|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;
								// 目標位置に移動
								moveto(data, target, flag);
								}*/
							}
						}

						else if (block_pattern == 2) {
							// ボールが見えていれば
							if (data.ball.distance > 0.0) {
								// 最近傍のパスラインに位置どる
								Position target = TargetPassline(data);

								// 回避フラグ
								int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;
								// 目標位置に移動
								moveto(data, target, flag);
							}
							// ボールが見えてない場合敵の近くにポジショニング
							else {
								// 最近傍のシュートラインに位置どる
								Position target = TargetShootline(data);

								// 回避フラグ
								int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;
								// 目標位置に移動
								moveto(data, target, flag);

								/*float d_min = 999.0;
								int target_num;
								// 敵情報
								for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
								if (data.obstacles[j].distance > 0.0 && !data.obstacles[j].teammate) {
								// 敵が自陣にいた場合のみ
								if (data.obstacles[j].position.x < -1.0){
								if (d_min > data.obstacles[j].distance && data.obstacles[j].distance >= 0.0) {
								d_min = data.obstacles[j].distance;
								target_num = j;
								}
								}
								}
								}

								// 目標地点
								Position target;
								if (d_min != 999.0) {
								target.x = data.obstacles[target_num].position.x - 1.0;
								target.y = data.obstacles[target_num].position.y;
								target.angle = muAngle(data.position, data.obstacles[target_num].position);
								}
								else {
								target.x = -4.5;
								target.y = 0.0;
								target.angle = 0.0;
								}

								// 回避フラグ
								int flag = MOVE_AVOID_OBSTACLE|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;
								// 目標位置に移動
								moveto(data, target, flag);*/
							}
						}

						else {
							// デフォルトではボールゲット
							if (data.ball.position.x < -1.0 && !checkTeamHaveBall(data)) {
								ballGet(data);
								//ballGet_Side(data);
							}
							else {
								Position target;
								target.x = -9.0 + radius_gamma;
								target.y = 0.0;
								target.angle = muAngle(data.position, data.ball.position);

								// 回避フラグ
								int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;
								// 目標位置に移動
								moveto(data, target, flag);
							}
						}
					} // 明らかにフリーでない場合（閉じ）
				} // ロールがδ以外（閉じ）
			}
			// ディフェンスが1台以下
			else {
				// ボールが見えてる
				if (data.ball.distance >= 0.0) {
					// ボールが移動範囲より遠い場合
					if (distance_goal2ball > radius_delta_max + 1.0) {
						// 予測ゲイン
						const double t = 0.1;

						// 目標地点
						Position target;
						target.x = radius_delta*cos(angle_goal2ball) - 9.0 + data.ball.speed.x * t;
						target.y = radius_delta*sin(angle_goal2ball) + data.ball.speed.y * t;
						target.angle = muAngle(data.position, data.ball.position);

						// 回避フラグ
						int flag = MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

						// 目標位置に移動
						moveto(data, target, flag);
					}
					// 移動範囲の最大半径からデフォルトの移動半径まで
					else if (distance_goal2ball > radius_delta && distance_goal2ball <= radius_delta_max + 1.0){
						// 自分がボールに一番近ければボールゲット
						if (checkNearestBall(data)) ballGet(data);
						else {
							// 予測ゲイン
							const double t = 0.1;

							// 目標地点
							Position target;
							target.x = radius_delta*cos(angle_goal2ball) - 9.0 + data.ball.speed.x * t;
							target.y = radius_delta*sin(angle_goal2ball) + data.ball.speed.y * t;
							target.angle = muAngle(data.position, data.ball.position);

							// 回避フラグ
							int flag = MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

							// 目標位置に移動
							moveto(data, target, flag);
						}
					}
					else {
						ballGet(data);
					}
				}
				// ボールが見えてない
				else {
					// 目標地点
					Position target;
					target.x = radius_delta - 9.0;
					target.y = 0.0;

					// 回避フラグ
					int flag = MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

					// 目標位置に移動
					moveto(data, target, flag);
				}
			}
		}
		// 通常時
		else {
			// 目標位置を計算
			Position target;
			switch (data.role) {
			case Role::Gamma:
				target.x = -9.0 + radius_gamma; //GAMMA_DEFENCE_X;
				target.y = 0.0; //GAMMA_DEFENCE_Y;
				break;
			default:
				target.x = radius_delta - 9.0;
				target.y = 0.0;
				break;
			}

			if (num < 3){
				target.x = radius_delta - 9.0; //DELTA_DEFENCE_X;
				target.y = 0.0; //DELTA_DEFENCE_Y;
			}

			// 回避フラグ
			int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;
			//int flag = MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;

			// 移動
			moveto(data, target, flag);
		}
	}
}





// --------------------------------------------------------------------------
// TargetShootline(データ)
// 最近傍のシュートラインへの最短距離を目的地として返す
// 戻り値 位置データ
// --------------------------------------------------------------------------
Position TargetShootline(Data &data) {
	// 目標地点
	Position target;

	// 直線パラメータ
	float d_min = 999.0;
	float a_min = 0;
	float b_min = 0;
	float c_min = 0;

	// 2番目の直線パラメータ
	float d_min2 = 999.0;
	float a_min2, b_min2, c_min2;

    int n = 0;

	// 最近傍のシュートラインをもつ敵を探索
	int target_obstacle_num = 9;
	int target_obstacle_num2;
	for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
		if (data.obstacles[j].distance > 0.0 && !data.obstacles[j].teammate) {
			// 敵が自陣にいた場合のみ
			if (data.obstacles[j].position.x < 0.0){
				float a = data.obstacles[j].position.y / (data.obstacles[j].position.x + 9);
				float b = -1.0;
				float c = a*9.0;
				// 自分とシュートラインとの距離
				float d = fabs(a*data.position.x + b*data.position.y + c) / sqrt(pow(a, 2) + 1);

				// 最近傍の線を探す
				if (d < d_min) {
					d_min = d;
					a_min = a;
					b_min = b;
					c_min = c;
					target_obstacle_num = j;
				}
                else if (d < d_min2) {
                    d_min2 = d;
				    a_min2 = a;
				    b_min2 = b;
				    c_min2 = c;
				    target_obstacle_num2 = j;
                }
			}
		}
	}

    printf("n = %d\n", n);

	// 目標のラインが見つかったら
	if (d_min != 999.0) {
		// 現在地とラインとの交点を算出
		// 予測ゲイン
		const double t = 0.1;

		float k = (a_min*data.position.x + b_min*data.position.y + c_min) / (pow(a_min, 2) + pow(b_min, 2)); // ラインとの交点算出用の係数
		target.x = data.position.x - (k * a_min) + data.obstacles[target_obstacle_num].speed.x * t;
		target.y = data.position.y - (k * b_min) + data.obstacles[target_obstacle_num].speed.y * t;
		target.angle = muAngle(data.position, data.ball.position);

		//      // ラインの障害物より自分の方がゴールから遠い場合、
		//      // または自分がほぼライン上に位置している場合障害物との距離を縮める
		//      if (data.position.x > -4.0 || (d_min < 0.5) || (data.myGoal.distance > muDistance(data.myGoal.position, data.obstacles[target_obstacle_num].position))) {
		//          float d_goal2obs = muDistance(data.myGoal.position, data.obstacles[target_obstacle_num].position);
		//          float r = 1.0; //障害物から何m手前に回り込むか
		//          float angle_goal2obs = muAngle(data.myGoal.position, data.obstacles[target_obstacle_num].position);
		//          target.x = (d_goal2obs-r) * cos(angle_goal2obs) - 9.0 + data.obstacles[target_obstacle_num].speed.x * t;
		//          target.y = (d_goal2obs-r) * sin(angle_goal2obs) + data.obstacles[target_obstacle_num].speed.y * t;
		//          target.angle = muAngle(data.position, data.ball.position);
		//      }

		//      // 自陣にボールがあった場合の処理
		//      if (data.ball.distance > 0 && data.ball.position.x < 0.0){
		//          // ボールの近くに仲間がいない場合、ボールよりもゴールから離れた位置には移動させない（δは除外）
		//          int ball_flag = 1;
		//          for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		//              if (data.teammates[i].role != Role::Delta && data.teammates[i].available) {
		//                  if (data.ball.distance > data.teammates[i].ball.distance) ball_flag = 0;
		//              }
		//          }
		//          if (ball_flag) {
		//              float d_goal2ball = muDistance(data.ball.position, data.myGoal.position);     
		//              if (d_goal2ball < data.myGoal.distance){ 
		//                  float angle_goal2obs = muAngle(data.myGoal.position, data.obstacles[target_obstacle_num].position);
		//                  target.x = (d_goal2ball) * cos(angle_goal2obs) - 9.0 + data.obstacles[target_obstacle_num].speed.x * t;
		//                  target.y = (d_goal2ball) * sin(angle_goal2obs) + data.obstacles[target_obstacle_num].speed.y * t;
		//                  target.angle = muAngle(data.position, data.ball.position);
		//              }
		//          }

		//      }
		//      /*// 目標値がδの行動範囲内だった場合の処理
		//      if (muDistance(data.myGoal.position, target) < radius_delta_max) {
		//          // δが目標地点にいる時は2番目の直線を目標とする
		//          if (d_min2 != 999.0){
		//              for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		//                  if (data.teammates[i].role == Role::Delta) {
		//                      if (fabs(data.teammates[i].myGoal.angle - muAngle(data.myGoal.position, target)) < 0.2*M_PI ) {
		//                          float k = (a_min2*data.position.x + b_min2*data.position.y + c_min2) / (pow(a_min2,2) + pow(b_min2,2)); // ラインとの交点算出用の係数
		//                          target.x = data.position.x - (k * a_min2) + data.obstacles[target_obstacle_num].speed.x * t;
		//                          target.y = data.position.y - (k * b_min2) + data.obstacles[target_obstacle_num].speed.y * t;
		//                          target.angle = muAngle(data.position, data.ball.position);
		//                      }
		//                  }
		//              }
		//          }
		//          // 2番目の直線がなかった場合ホームポジションに移動
		//          else {
		//              target.x = -9.0 + radius_gamma;
		//              target.y = 0.0;
		//              target.angle = muAngle(data.position, data.ball.position);
		//          }*/
		//      }

		// ラインの障害物より自分の方がゴールから遠い場合、
		// または自分がほぼライン上に位置している場合障害物との距離を縮める

		// 障害物-自分のベクトルと障害物-ゴールのベクトルの内積を算出（内積が負の時シュートの脅威となる位置にいない）
		double dot = (data.position.x - data.obstacles[target_obstacle_num].position.x)*(data.myGoal.position.x - data.obstacles[target_obstacle_num].position.x) + (data.position.y - data.obstacles[target_obstacle_num].position.y)*(data.myGoal.position.y - data.obstacles[target_obstacle_num].position.y);
		if (d_min < 0.5 || dot <= 0) {
			float d_goal2obs = muDistance(data.myGoal.position, data.obstacles[target_obstacle_num].position);
			float r = 1.0; //障害物から何m前に位置するか
			float angle_goal2obs = muAngle(data.myGoal.position, data.obstacles[target_obstacle_num].position);
			target.x = (d_goal2obs - r) * cos(angle_goal2obs) - 9.0 + data.obstacles[target_obstacle_num].speed.x * t;
			target.y = (d_goal2obs - r) * sin(angle_goal2obs) + data.obstacles[target_obstacle_num].speed.y * t;
			target.angle = muAngle(data.position, data.ball.position);
		}

		// 自陣にボールがあった場合の処理
		if (data.ball.distance > 0 && data.ball.position.x < 0.0){
			// ボールの近くに仲間（δは除外）がいない場合、ボール-ゴール間と同じ位置に移動
			int ball_flag = 1;
			for (int i = 0; i < MAX_ROBOT_NUM; i++) {
				if (data.teammates[i].role != Role::Delta && data.teammates[i].available) {
					if (data.ball.distance > data.teammates[i].ball.distance) ball_flag = 0;
				}
			}
			if (ball_flag) {
				float d_goal2ball = muDistance(data.ball.position, data.myGoal.position);
				if (d_goal2ball < data.myGoal.distance){
					float angle_goal2obs = muAngle(data.myGoal.position, data.obstacles[target_obstacle_num].position);
					target.x = (d_goal2ball)* cos(angle_goal2obs) - 9.0 + data.obstacles[target_obstacle_num].speed.x * t;
					target.y = (d_goal2ball)* sin(angle_goal2obs) + data.obstacles[target_obstacle_num].speed.y * t;
					target.angle = muAngle(data.position, data.ball.position);
				}
			}
		}

		// 目標地点がδの行動範囲内だった場合の処理
		if (muDistance(data.myGoal.position, target) < radius_delta + 1.0) {
			// 目標の障害物とゴール間の距離で行動を選択
			float dis_goal2obs = muDistance(data.obstacles[target_obstacle_num].position, data.myGoal.position);

			// 求めた距離がδの行動範囲より遠かった場合目標地点をδの行動範囲外に設定
			if (dis_goal2obs > radius_delta_max + 1.0) {
				float angle_goal2obs = muAngle(data.myGoal.position, data.obstacles[target_obstacle_num].position);
				target.x = (radius_delta_max)* cos(angle_goal2obs) - 9.0 + data.obstacles[target_obstacle_num].speed.x * t;
				target.y = (radius_delta_max)* sin(angle_goal2obs) + data.obstacles[target_obstacle_num].speed.y * t;
				target.angle = muAngle(data.position, data.ball.position);
			}
			// 障害物もδの行動範囲内にいた場合
			else {
				//// 味方が目標地点近くにいる時はホームポジションの少し後ろに戻る
				//for (int i = 0; i < MAX_ROBOT_NUM; i++) {
    //                if (data.teammates[i].available && muDistance(data.teammates[i].position, target) < 1.5) {
				//		target.x = -9.0 + radius_gamma - 1.0;
				//		target.y = 0.0;
				//		target.angle = muAngle(data.position, data.ball.position);
				//		break;
				//	}
				//}

                // δが目標地点付近にいる時は2番目の直線を目標とする
				if (d_min2 != 999.0){
				    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
				        if (data.teammates[i].role == Role::Delta) {
				            if (muDistance(target, data.teammates[i].position) <= 2.0) {
				                float k = (a_min2*data.position.x + b_min2*data.position.y + c_min2) / (pow(a_min2,2) + pow(b_min2,2)); // ラインとの交点算出用の係数
				                target.x = data.position.x - (k * a_min2) + data.obstacles[target_obstacle_num2].speed.x * t;
				                target.y = data.position.y - (k * b_min2) + data.obstacles[target_obstacle_num2].speed.y * t;
				                target.angle = muAngle(data.position, data.ball.position);
                            }
                        }
                    }
                }
                // 2番目がいなければホームポジション
                else {
                    target.x = -9.0 + radius_gamma;
				    target.y = 0.0;
				    target.angle = muAngle(data.position, data.ball.position);
                }



				/*
				// δが目標地点付近にいる時は2番目の直線を目標とする
				if (d_min2 != 999.0){
				for (int i = 0; i < MAX_ROBOT_NUM; i++) {
				if (data.teammates[i].role == Role::Delta) {
				if (muDistance(data.obstacles[target_obstacle_num].position, data.teammates[i].position) <= 1.0) {
				float k = (a_min2*data.position.x + b_min2*data.position.y + c_min2) / (pow(a_min2,2) + pow(b_min2,2)); // ラインとの交点算出用の係数
				target.x = data.position.x - (k * a_min2) + data.obstacles[target_obstacle_num].speed.x * t;
				target.y = data.position.y - (k * b_min2) + data.obstacles[target_obstacle_num].speed.y * t;
				target.angle = muAngle(data.position, data.ball.position);
				// 目標地点がδの行動範囲内だった場合の処理
				if (muDistance(data.myGoal.position, target) < radius_delta) {
				// 目標の障害物とゴール間の距離で行動を選択
				float dis_goal2obs = muDistance(data.obstacles[target_obstacle_num].position, data.myGoal.position);
				// 求めた距離がδの行動範囲より遠かった場合目標地点をδの行動範囲外に設定
				if (dis_goal2obs > radius_delta_max) {
				float angle_goal2obs = muAngle(data.myGoal.position, data.obstacles[target_obstacle_num].position);
				target.x = (radius_delta_max) * cos(angle_goal2obs) - 9.0 + data.obstacles[target_obstacle_num2].speed.x * t;
				target.y = (radius_delta_max) * sin(angle_goal2obs) + data.obstacles[target_obstacle_num2].speed.y * t;
				target.angle = muAngle(data.position, data.ball.position);
				}
				// 2番目もδの行動範囲内だった場合
				else {
				// δとの位置が近ければホームポジションに戻る
				if (muDistance(data.obstacles[target_obstacle_num2].position, data.teammates[i].position) <= 1.0) {
				target.x = -9.0 + radius_gamma;
				target.y = 0.0;
				target.angle = muAngle(data.position, data.ball.position);
				}
				}
				}
				}
				}

				}
				}
				// 2番目の直線がなかった場合ホームポジションに移動
				else {
				target.x = -9.0 + radius_gamma;
				target.y = 0.0;
				target.angle = muAngle(data.position, data.ball.position);
				}
				*/
			}
		}
	}
	// 目標のラインが見つからなかったら
	else {
		target.x = -9.0 + radius_gamma;
		target.y = 0.0;
		target.angle = muAngle(data.position, data.ball.position);
	}

	return target;
}


// --------------------------------------------------------------------------
// TargetPassline(データ)
// 最近傍のパスラインへの最短距離を目的地として返す
// 戻り値 位置データ
// --------------------------------------------------------------------------
Position TargetPassline(Data &data) {
	// 目標地点
	Position target;

	// 直線パラメータ
	float d_min = 999.0;
	float a_min, b_min, c_min;

	// 最近傍のパスラインをもつ敵を探索
	int target_obstacle_num;
	for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
		if (data.obstacles[j].distance > 0.0 && !data.obstacles[j].teammate) {
			// 敵が自陣にいた場合のみ
			if (data.obstacles[j].position.x < -2.0){
				// ボールに近い敵は除外
				if (muDistance(data.ball.position, data.obstacles[j].position) > 1.0) {
					float a = (data.obstacles[j].position.y - data.ball.position.y) / (data.obstacles[j].position.x - data.ball.position.x);
					float b = -1.0;
					float c = -a*data.obstacles[j].position.x + data.obstacles[j].position.y;
					// 自分とパスラインとの距離
					float d = fabs(a*data.position.x + b*data.position.y + c) / sqrt(pow(a, 2) + pow(b, 2));

					// 最近傍の線を探す
					if (d < d_min) {
						d_min = d;
						a_min = a;
						b_min = b;
						c_min = c;
						target_obstacle_num = j;
					}
				}
			}
		}
	}

	// 目標のラインが見つかったら
	if (d_min != 999.0) {
		// 現在地とラインとの交点を算出
		// 予測ゲイン
		const double t = 0.1;

		float k = (a_min*data.position.x + b_min*data.position.y + c_min) / (pow(a_min, 2) + pow(b_min, 2)); // ラインとの交点算出用の係数
		target.x = data.position.x - (k * a_min) + data.obstacles[target_obstacle_num].speed.x * t;
		target.y = data.position.y - (k * b_min) + data.obstacles[target_obstacle_num].speed.y * t;
		target.angle = muAngle(data.position, data.ball.position);

		// 回避フラグ
		int flag = MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

		// 敵陣にいる場合、
		// 又はボール、障害物間の距離よりボール、目標地点間の距離が長い場合障害物の手前に移動する
		if (data.position.x > -1.0 || (muDistance(data.ball.position, target) > muDistance(data.ball.position, data.obstacles[target_obstacle_num].position))) {
			//if (data.position.x > -1.0 || (data.ball.distance > muDistance(data.ball.position, data.obstacles[target_obstacle_num].position))) {
			float d_ball2obs = muDistance(data.ball.position, data.obstacles[target_obstacle_num].position);
			float r = 1.0; //障害物の何m手前に回り込むか
			float angle_ball2obs = muAngle(data.ball.position, data.obstacles[target_obstacle_num].position);
			target.x = (d_ball2obs - r) * cos(angle_ball2obs) + data.ball.position.x + data.obstacles[target_obstacle_num].speed.x * t;
			target.y = (d_ball2obs - r) * sin(angle_ball2obs) + data.ball.position.y + data.obstacles[target_obstacle_num].speed.y * t;
			target.angle = muAngle(data.position, data.ball.position);
		}
		// ボールを中心とした目的地と障害物との角度差が大きい（180度）場合、障害物の手前に移動する
		else if (fabs(M_PI - fabs(muAngle(data.ball.position, target) - muAngle(data.ball.position, data.obstacles[target_obstacle_num].position))) < 30.0) {
			float d_ball2obs = muDistance(data.ball.position, data.obstacles[target_obstacle_num].position);
			float r = 1.0; //ボールの何m手前に回り込むか
			float angle_ball2obs = muAngle(data.ball.position, data.obstacles[target_obstacle_num].position);
			target.x = (d_ball2obs - r) * cos(angle_ball2obs) + data.ball.position.x + data.obstacles[target_obstacle_num].speed.x * t;
			target.y = (d_ball2obs - r) * sin(angle_ball2obs) + data.ball.position.y + data.obstacles[target_obstacle_num].speed.y * t;
			target.angle = muAngle(data.position, data.ball.position);
		}

	}
	// 目標のラインが見つからなかったら
	else {
		target.x = -9.0 + radius_gamma;
		target.y = 0.0;
		target.angle = muAngle(data.position, data.ball.position);
	}

	return target;
}


