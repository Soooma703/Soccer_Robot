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

	// ドロップボール後
	static double drop_time = 0.0;
	if (data.lastAction == Action::DropBall) drop_time = muGetTickCount();
	if (muGetTickCount() - drop_time < 1000) {
		// 停止
		move(MAX_VELOCITY, 0.0, data.ball.angle);
		return;
	}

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

	// 緑の重心が一定以上ならコートの外にいる
	//if (data.greenMoment.distance > 1.0) outOfField = 1;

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
	else{
		switch (data.role) {
			// Alphaさん
		case Role::Alpha:
			offence(data);
			break;
			// Betaさん
		case Role::Beta:
			support(data);
			break;
#if INPLAY_PASS
			// Gammaさん(pass用)
		case Role::Gamma:
			//support(data);		// Gammaはレシーバのアシスト
			defence(data);			// Gammaは守備
			break;
#else
			// Gammaさん(nomal)
		case Role::Gamma:
			defence(data);
			break;
#endif
			// その他のみなさん
		default:
			defence(data);
			break;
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

