#include "./behavior.h"
namespace musashi_behavior{
#define TEST 1

// ROS 2 port: the legacy code left the non-commander side of role assignment
// commented out (it was unused with ROLE = 1). With dynamic roles
// (fixed_role = 0) the other robots now take the role the commander ordered,
// which reaches them through team/state (PlayerState.orders).
static void followCommanderOrders(Data &data, int commander)
{
	if (fixed_role() != 0 || data.role == Role::Goalie) return;
	if (commander < 1 || commander > MAX_ROBOT_NUM) return;
	const Teammate &c = data.teammates[commander - 1];
	if (!c.available) return;
	const int order = c.orders[data.id - 1];
	if (order >= Role::Alpha && order <= Role::Delta) data.role = order;
}

// --------------------------------------------------------------------------
// Behavior::choice(データ)
// 行動選択
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::choice(Data &data)
{
	checkTeamHaveBall_target(data);
	checkTeamNearBall_target(data);
	checkTeam2ndNearBall_target(data);

	// セットプレイ判定
	bool isMySetPlayPos = (data.action == Action::Position::MyKickOff || data.action == Action::Position::MyFreeKick || data.action == Action::Position::MyThrowIn || data.action == Action::Position::MyGoalKick || data.action == Action::Position::MyCornerKick || data.action == Action::Position::MyPenaltyKick || data.action == Action::Position::PassPractice || data.action == Action::Position::Demo || data.action == Action::Position::GameFuroOffence || data.action == Action::Position::GameFuroDefence);
	bool isMySetPlayRun = (data.action == Action::Run::MyKickOff || data.action == Action::Run::MyFreeKick || data.action == Action::Run::MyThrowIn || data.action == Action::Run::MyGoalKick || data.action == Action::Run::MyCornerKick || data.action == Action::Run::MyPenaltyKick || data.action == Action::Run::PassPractice || data.action == Action::Run::Demo || data.action == Action::Run::GameFuroOffence || data.action == Action::Run::GameFuroDefence);
	bool isMySetPlay = (isMySetPlayRun || isMySetPlayPos);
    bool isOppSetPlayPos  = (data.action == Action::Position::OppKickOff || data.action == Action::Position::OppFreeKick || data.action == Action::Position::OppThrowIn || data.action == Action::Position::OppGoalKick || data.action == Action::Position::OppCornerKick || data.action == Action::Position::OppPenaltyKick);
    bool isOppSetPlayRun  = (data.action == Action::Run::OppKickOff || data.action == Action::Run::OppFreeKick || data.action == Action::Run::OppThrowIn || data.action == Action::Run::OppGoalKick || data.action == Action::Run::OppCornerKick || data.action == Action::Run::OppPenaltyKick);
    bool isOppSetPlay     = (isOppSetPlayRun || isOppSetPlayPos);
	bool isGoal = (data.action == Action::MyGoal || data.action == Action::OppGoal);
    bool isSetPlay        = (isMySetPlay || isOppSetPlay || isGoal || data.action == Action::DropBall);

    // ボールを持っているか？
    data.haveBall = checkHaveBall(data);
#if TEST == 0
	int commander = data.id;
#elif TEST == 1

	int commander = data.id;


    // リーダー決定
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        // 番号が一番小さいプレイヤーをリーダーにする
        if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
            if (commander > data.teammates[i].id) commander = data.teammates[i].id;
        }
    }
#endif


    // スタート信号が来ましたよ
    if (data.action == Action::Start) {
        // ロールが決まってないときは番号で決める
        if (data.role == Role::Init) data.role = getDefaultRole(data);

        // 直前の動作がセットプレイなら対応する動作を
        if (data.lastAction == Action::Position::MyKickOff)           data.action = Action::Run::MyKickOff;
        else if (data.lastAction == Action::Position::MyFreeKick)     data.action = Action::Run::MyFreeKick;
        else if (data.lastAction == Action::Position::MyThrowIn)      data.action = Action::Run::MyThrowIn;
        else if (data.lastAction == Action::Position::MyGoalKick)     data.action = Action::Run::MyGoalKick;
        else if (data.lastAction == Action::Position::MyCornerKick)   data.action = Action::Run::MyCornerKick;
        else if (data.lastAction == Action::Position::MyPenaltyKick)  data.action = Action::Run::MyPenaltyKick;
        else if (data.lastAction == Action::Position::OppKickOff)     data.action = Action::Run::OppKickOff;
        else if (data.lastAction == Action::Position::OppFreeKick)    data.action = Action::Run::OppFreeKick;
        else if (data.lastAction == Action::Position::OppThrowIn)     data.action = Action::Run::OppThrowIn;
        else if (data.lastAction == Action::Position::OppGoalKick)    data.action = Action::Run::OppGoalKick;
        else if (data.lastAction == Action::Position::OppCornerKick)  data.action = Action::Run::OppCornerKick;
        else if (data.lastAction == Action::Position::OppPenaltyKick) data.action = Action::Run::OppPenaltyKick;
		else if (data.lastAction == Action::Position::PassPractice)   data.action = Action::Run::PassPractice;
		else if (data.lastAction == Action::Position::Demo)           data.action = Action::Run::Demo;
		else if (data.lastAction == Action::Position::GameFuroOffence)       data.action = Action::Run::GameFuroOffence;
		else if (data.lastAction == Action::Position::GameFuroDefence)       data.action = Action::Run::GameFuroDefence;
		else if (data.lastAction == Action::Run::MyKickOff)           data.action = Action::Run::MyKickOff;
        else if (data.lastAction == Action::Run::MyFreeKick)          data.action = Action::Run::MyFreeKick;
        else if (data.lastAction == Action::Run::MyThrowIn)           data.action = Action::Run::MyThrowIn;
        else if (data.lastAction == Action::Run::MyGoalKick)          data.action = Action::Run::MyGoalKick;
        else if (data.lastAction == Action::Run::MyCornerKick)        data.action = Action::Run::MyCornerKick;
        else if (data.lastAction == Action::Run::MyPenaltyKick)       data.action = Action::Run::MyPenaltyKick;
        else if (data.lastAction == Action::Run::OppKickOff)          data.action = Action::Run::OppKickOff;
        else if (data.lastAction == Action::Run::OppFreeKick)         data.action = Action::Run::OppFreeKick;
        else if (data.lastAction == Action::Run::OppThrowIn)          data.action = Action::Run::OppThrowIn;
        else if (data.lastAction == Action::Run::OppGoalKick)         data.action = Action::Run::OppGoalKick;
        else if (data.lastAction == Action::Run::OppCornerKick)       data.action = Action::Run::OppCornerKick;
        else if (data.lastAction == Action::Run::OppPenaltyKick)      data.action = Action::Run::OppPenaltyKick;
		else if (data.lastAction == Action::Run::PassPractice)        data.action = Action::Run::PassPractice;
		else if (data.lastAction == Action::Run::Demo)                data.action = Action::Run::Demo;
		else if (data.lastAction == Action::Run::GameFuroOffence)            data.action = Action::Run::GameFuroOffence;
		else if (data.lastAction == Action::Run::GameFuroDefence)            data.action = Action::Run::GameFuroDefence;
		// そうでなければインプレイ
        else data.action = Action::InPlay;
    }
    // インプレイ
	else if (data.action == Action::InPlay) {
		// リーダーがロールを決定
		if (data.id == commander) {
			// ボールを持っているかチェック
		int call = 0;
		int have[MAX_ROBOT_NUM];
		static int last_have[MAX_ROBOT_NUM];
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
				have[i] = data.teammates[i].haveBall;
			}
			else {
				if (i == data.id - 1) have[i] = data.haveBall;
				else                  have[i] = 0;
			}
		}

		// ボールを保持している仲間が変化したら
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			// ロールを切り替える
			if (have[i] && !last_have[i]) call = 1;
			last_have[i] = have[i];
		}

		// ロール更新
		// ROS 2 port: also re-evaluate once a second, so the player nearest the ball
		// becomes Alpha even when nobody gains the ball (legacy: only on a change of holder).
		static double last_role_call = 0.0;
		if (muGetTickCount() - last_role_call > 1000.0) call = 1;
		if (call) {
			data.role = getInPlayRole(data);
			last_role_call = muGetTickCount();
		}
		}
		else {
		    // リーダーからの指令
		followCommanderOrders(data, commander);  // was commented out in legacy
}
	}
	// セットプレイ
	else if (isSetPlay) {
		// 味方側
		if (isMySetPlay) {
			// ポジショニング
			if (isMySetPlayPos) {
				// リーダーがロールを決定
				if (data.id == commander) {
					if (data.state == State::Init) data.role = getSetPlayRole(data);
				}
				else {
					// リーダーからの指令
					followCommanderOrders(data, commander);  // was commented out in legacy

				}
			}
		}
		// 敵側
		else if (isOppSetPlay) {
			// ポジショニング
			if (isOppSetPlayPos) {
				// リーダーがロールを決定
				if (data.id == commander) {
					if (data.state == State::Init) data.role = getSetPlayRole(data);
				}
				else {
					// リーダーからの指令
					followCommanderOrders(data, commander);  // was commented out in legacy
}
			}
		}
		
		// その他
		else {
			// リーダーがロールを決定
			if (data.id == commander) {
				if (data.state == State::Init) data.role = getSetPlayRole(data);
			}
			else {
				// リーダーからの指令
				followCommanderOrders(data, commander);  // was commented out in legacy
}
		}

		// タイマーを初期化
		illegalTime = muGetTickCount();
	}
	// その他
	else {
		// タイマーを初期化
		illegalTime = muGetTickCount();
	}
}

}  // namespace musashi_behavior
