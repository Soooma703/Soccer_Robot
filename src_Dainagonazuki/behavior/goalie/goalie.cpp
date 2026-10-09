#include "./goalie.h"
#include "../behavior.h"


// --------------------------------------------------------------------------
// Behavior::goalieRun(データ)
// 行動実行
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::goalieRun(Data &data)
{
    // 行動
    switch (data.action) {
        // インプレイ
        case Action::InPlay:
            goalieInPlay(data);
            break;
        // セットプレイ
        case Action::Run::MyKickOff:
        case Action::Run::OppKickOff:
        case Action::Run::MyFreeKick:
        case Action::Run::OppFreeKick:
        case Action::Run::MyThrowIn:
        case Action::Run::OppThrowIn:
        case Action::Run::MyGoalKick:
        case Action::Run::OppGoalKick:
        case Action::Run::MyCornerKick:
        case Action::Run::OppCornerKick:
        case Action::Run::MyPenaltyKick:
        case Action::Run::OppPenaltyKick:
        case Action::DropBall:
            goalieSetPlay(data);
            break;
        // セットプレイ(ポジショニング)
        case Action::Position::MyKickOff:
        case Action::Position::OppKickOff:
        case Action::Position::MyFreeKick:
        case Action::Position::OppFreeKick:
        case Action::Position::MyThrowIn:
        case Action::Position::OppThrowIn:
        case Action::Position::MyGoalKick:
        case Action::Position::OppGoalKick:
        case Action::Position::MyCornerKick:
        case Action::Position::OppCornerKick:
        case Action::Position::MyPenaltyKick:
        case Action::Position::OppPenaltyKick:
        case Action::MyGoal:
        case Action::OppGoal:
            goalieInPlay(data);
            break;
        // コンパス校正
        case Action::CalibCompass:
            calibCompass(data);
            break;
		//// ボールキャリブレーション  vision.h読み込むと不具合出るかも？一応コメントアウト
		//case Action::CalibBall:
		//	calibBall(data);
		//	break;
        // リモート
        default:
            remote(data);
            break;
    }
}

// --------------------------------------------------------------------------
// Behavior::goalieInPlay(データ)
// インプレイ中の動作
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::goalieInPlay(Data &data)
{
    if (data.ball.distance < 0.0) {
        home(data);
    }
    else {
        double x = 0.5;
        double y = 0.0;

        // ボール予測
        Position ball;
        ball.x = data.ball.position.x + data.ball.speed.x;
        ball.y = data.ball.position.y + data.ball.speed.y;
        double angle = muAngle(data.myGoal.position, ball);

        // 目標点計算
        Position target;
        target.x = data.myGoal.position.x + x * cos(angle) - y * sin(angle);
        target.y = data.myGoal.position.y + x * sin(angle) + y * cos(angle);
        target.angle = muAngle(data.position, data.ball.position);
        if (target.y >  GOAL_WIDTH/2) target.y =  GOAL_WIDTH/2;
        if (target.y < -GOAL_WIDTH/2) target.y = -GOAL_WIDTH/2;

        // 回避フラグ
        int flag = MOVE_AVOID_OUT_OF_FIELD;

        // 移動
        moveto(data, target, flag);
    }
}

// --------------------------------------------------------------------------
// Behavior::goalieSetPlay(データ)
// セットプレイ中の動作
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::goalieSetPlay(Data &data)
{
    goalieInPlay(data);
}