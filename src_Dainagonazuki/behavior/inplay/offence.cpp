#include "./inplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::offence(データ)
// OF(オフェンス)の行動
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::offence(Data &data)
{
	int num = 0;
	static int last_have = 0;
	static int flag_haveBall = 0;
	//moveto(data, 6.0, 4.5, 0.0);
	//return;
	//moveto(data, data.position.x, data.position.y, muAngle(data.position, data.ball.position));
	//ccreturn;
	data.ballget = 0;
	int pass_flag = 0;
	pass_flag = pass(data);
	//printf("\0x1b[2:60H");
	//printf("pass_flag = %d \n ", pass_flag);


	if (last_have != data.haveBall && data.haveBall){
		// haveballした位置の保存
		data.haveball_position.x = data.ball.position.x;
		data.haveball_position.y = data.ball.position.y;
	}
	last_have = data.haveBall;

	// プレイヤーを数える
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) num++;
	}

	// Betaの情報
	int betaState = State::Init;
	Position betaPosition;
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].available && data.teammates[i].role == Role::Beta) {
			betaState = data.teammates[i].state;
			betaPosition = data.teammates[i].position;
		}
	}

	// パス後
	static double pass_time = muGetTickCount();
	static int state = 0;
	if (data.state == State::InPlay::ReStart) {
		// 停止
		stop();

		// 1秒経過したら初期化
		if (muGetTickCount() - pass_time > 3000) data.state = State::Init;

		return;
	}
#if INPLAY_PASS
	//// パスした後は停止する（pass_stateが更新されているとき）
	else if (data.pass_state == 1){
		if (state == 0)			stop();
		// 0.5秒経過したら次へ
		if (muGetTickCount() - pass_time > 500 && state == 0){
			state = 1;
		}
		if (state == 1){
			// pass失敗していたらstateを戻す
			if (data.haveBall){
				data.pass_state = 0;
				state = 0;
				data.state = State::Init;
			}
			// 成功していたらstop
			else{
				state = 0;
				//4秒経過したら全て初期化
				if (muGetTickCount() - pass_time > 2500 && state == 0){
					data.pass_state = 0;
					data.choice_area = 1;
					data.state = State::Init;
				}
			}
		}
		return;
	}
#endif
	else pass_time = muGetTickCount();

	// ドロップボール後
	static double drop_time = 0.0;
	if (data.lastAction == Action::DropBall) drop_time = muGetTickCount();
	if (muGetTickCount() - drop_time < 1000) {
		// 停止
		move(MAX_VELOCITY, 0.0, data.ball.angle);
		return;
	}

	// 最後に見えたボール位置
	static Object lastBall = data.ball;

	// ボールが見えない
	if (data.ball.distance < 0.0) {
		// 基準位置を計算
		double x = -3.0;
		double y = 0.0;
		double angle = muAngle(data.myGoal.position, lastBall.position);

		// 目標位置を計算
		//BALLが見えないときにlastBallが値が正しくなくなってmovetoがおかしくなるので修正が必要(2017/04/26武村コメント）
		double X = lastBall.position.x + x * cos(angle) - y * sin(angle);
		double Y = lastBall.position.y + x * sin(angle) + y * cos(angle);
		double R = muAngle(data.position, lastBall.position);

		// 回避フラグ
		int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

		// 目標位置に移動
		moveto(data, X, Y, R, flag);
	}
	// ボール見えた
	else {
		// ボール情報を保存
		lastBall = data.ball;

		// ボールを持っている
		//if (data.haveBall == 1 && flag_haveBall > 15) {
		if (data.haveBall == 1) {
#if INPLAY_PASS
				int available = 0;        //生きてる判定用
				double goalAngle = muAngle(data.position, data.goal.position);
				//pass_flag = pass(data);
				// ドリブルする
				// ボールを取得した場所が自陣なら有無をいわさずパス行動
				if (data.haveball_position.x < 0.5) {
					dribble_for_pass(data);
				}
				// ボールの位置がゴールに近い時(5m内)はシュートするドリブルに切り替える
				// センタリングが必要な位置ならパスを行う
				else if (data.goal.distance < PASS_OFFSET) {
					if (fabs(goalAngle) > M_PI / 3) {
						if (pass_flag == 0)
							dribble(data);
						else
							dribble(data);
					}
					else {
						dribble(data);
					}
				}
				else {
					for (int i = 0; i < MAX_ROBOT_NUM; i++) {
						//betaかgammaが生きているのか確認
						if ((data.teammates[i].available && data.teammates[i].role == Role::Beta) || (data.teammates[i].available && data.teammates[i].role == Role::Gamma)) {
							available = 1;
						}
					}
					// betaかgammaが生きている時にパス
					if (available == 1)             dribble(data);
					else                            dribble(data);
				}
#else
				// ドリブルする
				dribble(data);

#endif
			
		}else
		// ボールを持っていない
		/*else{
			if (data.haveBall == 1) {
				flag_haveBall++;
				printf("FLAG:%d", flag_haveBall);
			}*/
			
			// 互いのボールの距離が5m以内の時にどちらがballに近いか判断する
			// 味方が近い時
			if (checkTeamNearBall(data, 5.0, 2.0)) {
			//// ボールが近いorボールが近くて自分がボールより相手ゴール側にいる
			//if (data.ball.distance < 1.0 || (data.ball.distance < 2.0 && data.ball.position.x > data.position.x)) {
			//	// ボール回避
			//	move(2.0, data.ball.angle + M_PI, 0.0);
			//}
			//// ボールが遠い
			//else {
			// 仲間の情報(Beta or gammaがエリア内)
			int beta_in_area = 0;
#if INPLAY_PASS
			for (int i = 0; i < MAX_ROBOT_NUM; i++) {
				if (data.teammates[i].available) {
					if (data.teammates[i].role == Role::Beta || data.teammates[i].role == Role::Gamma) {
						if (data.teammates[i].ball.distance < 3.0 || (data.teammates[i].ball.distance < 4.0 && data.teammates[i].ball.position.x > data.teammates[i].position.x)) beta_in_area = 1;
					}
				}
			}
			// Betaがエリア内カバーに入る
			if (beta_in_area) cover(data);
#else
			for (int i = 0; i < MAX_ROBOT_NUM; i++) {
				if (data.teammates[i].available && data.teammates[i].role == Role::Beta) {
					if (data.teammates[i].ball.distance < 1.0 || (data.teammates[i].ball.distance < 2.0 && data.teammates[i].ball.position.x > data.teammates[i].position.x)) beta_in_area = 1;
				}
			}
			// Betaがエリア内カバーに入る
			if (beta_in_area) cover(data);
#endif
			// エリア外
			else			  ballGet(data);
			//}
			}
			// 仲間がボールから遠い
			else {
				// ボール速度の相対角度
				double ball_speed_angle = fabs(data.position.angle - data.ball.speed.theta);
				// ボールが自分に向かってきている時、sway
				//// ボールの速度が0.8m/s以上の時（止まっているor遅い時は自分からボールゲットする）
				//if (ball_speed_angle > 160 * DEG_TO_RAD && ball_speed_angle < 200 * DEG_TO_RAD && data.ball.speed.norm > 0.8){
				//	// PD制御
				//	const double P = 20.0, D = 5.0;
				//	//double last = 0.0;//上の初期化に入れた
				//	double sub_get = 0.0;
				//	static double sway_get;
				//	static double ball_last_get = fabs(data.ball.angle);
				//	sub_get = fabs(data.ball.angle);
				//	sway_get = (P * sub_get) + (D * (sub_get - ball_last_get));
				//	ball_last_get = sub_get;

				//	move(sway_get, (data.ball.angle > 0.0) ? M_PI / 2.0 : -M_PI / 2.0, data.ball.angle);
				//	return;
				//}

				//ボールゲットのための角速度制限ON
				data.ballget = 1;
				flag_haveBall = 0;
				ballGet(data);
		}
	}
}