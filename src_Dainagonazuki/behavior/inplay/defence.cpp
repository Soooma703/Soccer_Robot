#include "./defence.h"

#define BALL_GET 1

// --------------------------------------------------------------------------
// Behavior::defence(データ)
// DF(ディフェンス)の行動
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::defence(Data &data){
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
			target.x = DELTA_DEFENCE_X;
			target.y = GAMMA_DEFENCE_Y;
			break;
		default:
			target.x = DELTA_DEFENCE_X;
			target.y = DELTA_DEFENCE_Y;
			break;
		}

		// 4台目のロボットがいない時はデルタの位置取り
		if (num < 3) {
			target.x = DELTA_DEFENCE_X;
			target.y = DELTA_DEFENCE_Y;
		}

		// 回避フラグ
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
			// 自分がballに近い時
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
				}
			}
			// ディフェンスが1台以下
			else {
				// ボールゲット
				ballGet(data);
			}
		}
		// 通常時
		else {
			// 目標位置を計算
			Position target;
			switch (data.role) {
			case Role::Gamma:
				target.x = DELTA_DEFENCE_X;
				target.y = GAMMA_DEFENCE_Y;
				break;
			default:
				target.x = DELTA_DEFENCE_X;
				target.y = DELTA_DEFENCE_Y;
				break;
			}

			// 4台目のロボットがいない時はデルタの位置取り
			if (num < 3) {
				target.x = DELTA_DEFENCE_X;
				target.y = DELTA_DEFENCE_Y;
			}

			// 回避フラグ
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
			//                x = DELTA_DEFENCE_X;
			//                y = DELTA_DEFENCE_Y;
			//                break;
			//            default:
			//                x = DELTA_DEFENCE_X;
			//                y = DELTA_DEFENCE_Y;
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
			//int flag = MOVE_AVOID_BALL_1M|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;

			//// 移動
			//moveto(data, target, flag);
		}
	}
}