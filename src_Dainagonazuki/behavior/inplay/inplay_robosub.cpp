#include "./inplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::inPlay(データ)
// インプレイ中の動作
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::inPlay(Data &data)
{
	int numMy = 0, numOpp = 0;
	int illegalAtk = 0, illegalDef = 0, outOfField = 0;
	int now_player = 0;

	//////////////////////// ドロップボール後//////////////////////////////////////////
	static double drop_time = 0.0;
	if (data.lastAction == Action::DropBall) drop_time = muGetTickCount();
	if (muGetTickCount() - drop_time < 1000) {
		// 停止
		move(MAX_VELOCITY, 0.0, data.ball.angle);
		return;
	}
	//////////////////////// ドロップボール後//////////////////////////////////////////

	// 敵側
	if (data.position.x > FIELD_HEIGHT / 2 - PENALTY_AREA_HEIGHT && fabs(data.position.y) < PENALTY_AREA_WIDTH / 2) {
		data.O_state = OffenceState::inplay_Opp;
		// 増やす
		numOpp++;

		// 仲間の誰かが入ってたら脱出
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].position.x > FIELD_HEIGHT / 2 - PENALTY_AREA_HEIGHT && fabs(data.teammates[i].position.y) < PENALTY_AREA_WIDTH / 2) numOpp++;
		}
		if (numOpp > 1 && data.role != Role::Alpha) illegalAtk = 1;

		// 時間切れになったら脱出
		if ((muGetTickCount() - illegalTime) > ILLEGAL_TIME) illegalAtk = 1;

		// ゴールエリアに入ったら即脱出
		if (data.position.x > FIELD_HEIGHT / 2 - GOAL_AREA_HEIGHT && fabs(data.position.y) < GOAL_AREA_WIDTH / 2) illegalAtk = 1;
	}
	// 味方側
	else if (data.position.x < -FIELD_HEIGHT / 2 + PENALTY_AREA_HEIGHT && fabs(data.position.y) < PENALTY_AREA_WIDTH / 2) {
		data.O_state = OffenceState::inplay_My;
		// 増やす
		numMy++;

		// 仲間の誰かが入ってたら脱出
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].position.x < -FIELD_HEIGHT / 2 + PENALTY_AREA_HEIGHT && fabs(data.teammates[i].position.y) < PENALTY_AREA_WIDTH / 2) numMy++;
		}
		if (numMy > 2 && data.role != Role::Alpha) illegalDef = 1;

		// ゴールエリアに入ったら即脱出
		if (data.position.x < -FIELD_HEIGHT / 2 + GOAL_AREA_HEIGHT && fabs(data.position.y) < GOAL_AREA_WIDTH / 2) illegalDef = 1;

		// 時間切れになったら脱出
		if ((muGetTickCount() - illegalTime) > ILLEGAL_TIME) illegalDef = 1;
	}
	// イリーガルじゃない
	else {
		data.O_state = OffenceState::inplay_Nonill;
		illegalAtk = illegalDef = 0;
		illegalTime = muGetTickCount();
	}


	// イリーガルオフェンス→脱出
	if (illegalAtk) {
		data.O_state = OffenceState::inplay_Ill_Att;
		double goAngle = muAngle(data.position, muPoint(data.goal.position.x + 2.0, data.goal.position.y), data.position.angle) + M_PI;
		move(1.5, goAngle, 0.0);
		printf("脱出(Illegal Attack)\n");
	}
	// イリーガルディフェンス→脱出
	else if (illegalDef) {
		data.O_state = OffenceState::inplay_Ill_Def;
		double goAngle = muAngle(data.position, muPoint(data.myGoal.position.x - 2.0, data.myGoal.position.y), data.position.angle) + M_PI;
		move(1.5, goAngle, 0.0);
		printf("脱出(Illegal Defence)\n");
	}
	// フィールド外に出た→フィールド内に復帰
	else if (outOfField) {
		data.O_state = OffenceState::inplay_Ill_Fie;
		move(1.0, data.greenMoment.angle, 0.0);
		printf("復帰(Out of field)\n");
	}
	// オフェンス/ディフェンス
	else {



			//3点セット
		//////////////////////////////////////////////
		//haveball確認
		data.haveBall = checkHaveBall(data);
		//ballに一番近い選手を見つける
		checkTeamNearBall_target(data);
		//チームの誰がボールを持っているか
		checkTeamHaveBall_target(data);
		////////////////////////////////////////////
		//レシーバかチェックする
		// data.team_receiver = check_receiver(data); 


		printf("nearst_role    %d \n", data.team_nearestball_role);
		printf("haveball_id  %d \n", data.team_haveball_id);


		//ボールが見えない対策 and ボールがエリア外にあるときの対策
		if (data.team_nearestball_role == 0) {//ボールが誰も見えないときホムポジへ  20170725 町田
			PlaySound(FILE_MODE3_SOUND, NULL, SND_ASYNC);
			home(data);
			return;
		}
		////ボールが見えていてもエリア外にあるときもホームに戻る
		//if (fabs(data.ball.position.x) > FIELD_HEIGHT / 2 || fabs(data.ball.position.y) > FIELD_WIDTH / 2){//ボールがエリア外のとき 20171108 高木
		//	home(data);
		//	return;
		//}
		printf("loose_ball %d \n", check_loose_ball(data));

		////  攻撃モード  /////////////////////////////////////////////
		if (data.team_haveball_role != 0) {
			static int flag_count;

			//  ボール保持者なら  -------------------------------------
			//シュート！！！
			if (data.haveBall) {
				Position target;
				target.x = data.position.x;
				target.y = data.position.y;
				target.angle = data.goal.angle;
				if (turnAroundBall_for_pass(data, target.angle, 1.0) == 0) {
					flag_count = 0;
				}
				else {
					flag_count++;
				}
				if (flag_count == 2) {
					//シュートを決める
					hardware.kicker.power = KICKER_MID_POWER;
					// リスタート状態にする
					data.state = State::SetPlay::ReStart;
				}
				
			}
			//  それ以外  --------------------------------------------
			else {
				//シュートするやつとゴールとの中間に待機
				Position target;
				target.x = data.teammates[data.team_haveball_id].position.x + ((4.0 - data.teammates[data.team_haveball_id].position.x)/2);
				target.y = (data.teammates[data.team_haveball_id].position.y > 0) ? 1.5 : -1.5;
				target.angle = muAngle(data.position, data.ball.position);
				moveto(data, target, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE);
					

			}
		}
		//else if (data.team_receiver_role != 0) {
		//	//  レシーバーなら ----------------------------------------
		//	if (data.role == data.receiver) {

		//		/*now_player = RECEIVER;
		//		printf("receiver \n");
		//		PlaySound(FILE_DESTROY_SOUND, NULL, SND_ASYNC);*/
		//	}
		//	else {
		//		now_player = FOLLOWER;
		//		PlaySound(FILE_PAGE_SOUND, NULL, SND_ASYNC);
		//		attacker_positioning(data);
		//		printf("fallower \n");
		//	}
		//}
		else if (check_loose_ball(data)) {
			//  ルーズボール攻撃時のアタッカー
			if (data.role == data.team_nearestball_role) {
				//ボールを取りに行く
				Position target;
				target.x = data.ball.position.x;
				target.y = data.ball.position.y;
				target.angle = muAngle(data.position, data.ball.position);
				moveto_forballget_avi(data, target.x, target.y, target.angle, 1.5, 0);
				
			}
			//  それ以外  --------------------------------------------
			else {
				Position target;
				target.x = data.teammates[data.team_haveball_id].position.x + ((4.0 - data.teammates[data.team_haveball_id].position.x) / 2);
				target.y = (data.teammates[data.team_haveball_id].position.y > 0) ? 1.5 : -1.5;
				target.angle = muAngle(data.position, data.ball.position);
				if (moveto(data, target, MOVE_AVOID_BALL | MOVE_AVOID_OBSTACLE)) {
					data.action = Action::Stop;
				}
				
			}
		}

	}
}




    

// --------------------------------------------------------------------------
// Behavior::inPlay(データ)
// インプレイ中の動作
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::CheckPoint(Data &data)
{
	static double randAngle = 0.0;
	static double r_move;
	static int t_flag = 0;

	//チェックポイントを行き来する
	if (data.action == Action::InPlay){
		switch (data.state){
		case State::Init:
			//printf("State :: %d\n", data.state);  だめ
			data.state = Action::Position::Position1;

			break;

		case Action::Position::Position1:
			//t_flag = 0;
			
			//printf("State :: %d\n", data.state);　だめ
			if (moveto(data, 0.0, -4.0, randAngle, 0)){
				if (t_flag == 0)
					r_move = muGetTickCount();
				
				if (muGetTickCount() - r_move < 1000)
				{
					t_flag = 1;
				}
				else
				{
					t_flag = 2;
				}
				if (t_flag == 2)
				     data.state = Action::Position::Position2;
				else
				{

				}
				//}
				//randAngle = muLimit2PI(randAngle + (M_PI / 6.0) * (double)muRandRange(1, 11));
			}
			break;

		case Action::Position::Position2:
			//printf("State :: %d\n", data.state);　だめ
			if (moveto(data, 5.0, -4.0,/*7.0, -4.0,*/ randAngle, 0)){
				if (t_flag == 2)
					r_move = muGetTickCount();

				if (muGetTickCount() - r_move < 1000)
				{
					t_flag = 1;
				}
				else
				{
					t_flag = 0;
				}
				if (t_flag == 0)
				{
					//data.state = Action::Position::Position2;
					data.state = 0;
					//t_flag = 0;
				}
				else
				{

				}

					
			}
			break;
		}
	}
	else{
		//stop();
	}

}

