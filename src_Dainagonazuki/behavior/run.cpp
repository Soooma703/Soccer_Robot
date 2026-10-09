#include "./behavior.h"

// --------------------------------------------------------------------------
// Behavior::run(データ)
// 行動実行 ラベルはenumよりnamespaceの方がカッコいい
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::run(Data &data)
{
	int target_x = 5.0;
	int target_y = 2.0;
	int target_r = data.myGoal.angle ;

	// 行動
	switch (data.action) {
		// インプレイ
	case Action::InPlay:
		inPlay(data);
		break;
		// パス練習
	case Action::Run::PassPractice:
		// printf("Pass Practice          \n");
		runPassPractice(data);
		break;
		// パス練習(ポジショニング)
	case Action::Position::PassPractice:
		// printf("Position Pass Practice      \n");
		posPassPractice(data);
		break;
		// デモ
	case Action::Run::Demo:
		// printf("Pass Practice          \n");
		runDemo(data);
		break;
		// デモ(ポジショニング)
	case Action::Position::Demo:
		// printf("Position Pass Practice      \n");
		posDemo(data);
		break;
		// FuroDemo
	case Action::Run::GameFuroOffence:
		// printf("Pass Practice          \n");
		runGameFuroOffence(data);
		break;
		// デモ(ポジショニング)
	case Action::Position::GameFuroOffence:
		// printf("Position Pass Practice      \n");
		posGameFuroOffence(data);
		break;
		// FuroDemo
	case Action::Run::GameFuroDefence:
		// printf("Pass Practice          \n");
		runGameFuroDefence(data);
		break;
		// デモ(ポジショニング)
	case Action::Position::GameFuroDefence:
		// printf("Position Pass Practice      \n");
		posGameFuroDefence(data);
		break;
		// キックオフ
        case Action::Run::MyKickOff:
            printf("Run My Kick Off           \n");
            runMyKickOff(data);
            break;
        // キックオフ(ポジショニング)
        case Action::Position::MyKickOff:
            printf("Position My Kick Off      \n");
            posMyKickOff(data);
            break;
        // 相手キックオフ
        case Action::Run::OppKickOff:
            printf("Run Opp Kick Off          \n");
            runOppKickOff(data);
            break;
        // 相手キックオフ(ポジショニング)
        case Action::Position::OppKickOff:
            printf("Position Opp Kick Off     \n");
            posOppKickOff(data);
            break;
        // フリーキック
        case Action::Run::MyFreeKick:
            printf("Run My Free Kick          \n");
            runMyFreeKick(data);
            break;
        // フリーキック(ポジショニング)
        case Action::Position::MyFreeKick:
            printf("Position My Free Kick     \n");
            posMyFreeKick(data);
            break;
        // 相手フリーキック
        case Action::Run::OppFreeKick:
            printf("Run Opp Free Kick         \n");
            runOppFreeKick(data);
            break;
        // 相手フリーキック(ポジショニング)
        case Action::Position::OppFreeKick:
            printf("Position Opp Free Kick    \n");
            posOppFreeKick(data);
            break;
        // スローイン
        case Action::Run::MyThrowIn:
            printf("Run My Throw In           \n");
            runMyThrowIn(data);
            break;
        // スローイン(ポジショニング)
        case Action::Position::MyThrowIn:
            printf("Position My Throw In      \n");
            posMyThrowIn(data);
            break;
        // 相手スローイン
        case Action::Run::OppThrowIn:
            printf("Run Opp Throw In          \n");
            runOppThrowIn(data);
            break;
        // 相手スローイン(ポジショニング)
        case Action::Position::OppThrowIn:
            printf("Position Opp Throw In     \n");
            posOppThrowIn(data);
            break;
        // ゴールキック
        case Action::Run::MyGoalKick:
            printf("Run My Goal Kick          \n");
            runMyGoalKick(data);
			break;
        // ゴールキック(ポジショニング)
        case Action::Position::MyGoalKick:
            printf("Position My Goal Kick     \n");
            posMyGoalKick(data);
            break;
        // 相手ゴールキック
        case Action::Run::OppGoalKick:
            printf("Run Opp Goal Kick         \n");
            runOppGoalKick(data);
            break;
        // 相手ゴールキック(ポジショニング)
        case Action::Position::OppGoalKick:
            printf("Position Opp Goal Kick    \n");
            posOppGoalKick(data);
            break;
        // コーナーキック
        case Action::Run::MyCornerKick:
            printf("Run My Corner Kick        \n");
            runMyCornerKick(data);
            break;
        // コーナーキック(ポジショニング)
        case Action::Position::MyCornerKick:
            printf("Position My Corner Kick   \n");
            posMyCornerKick(data);
            break;
        // 相手コーナーキック
        case Action::Run::OppCornerKick:
            printf("Run Opp Corner Kick       \n");
            runOppCornerKick(data);
            break;
        // 相手コーナーキック(ポジショニング)
        case Action::Position::OppCornerKick:
            printf("Position Opp Corner Kick  \n");
            posOppCornerKick(data);
            break;
        // ペナルティキック
        case Action::Run::MyPenaltyKick:
            printf("Run My Penalty Kick       \n");
            runMyPenaltyKick(data);
            break;
        // ペナルティキック(ポジショニング)
        case Action::Position::MyPenaltyKick:
            printf("Position My Penalty Kick  \n");
            posMyPenaltyKick(data);
            break;
        // 相手ペナルティキック
        case Action::Run::OppPenaltyKick:
            printf("Run Opp Penalty Kick      \n");
            runOppPenaltyKick(data);
            break;
        // 相手ペナルティキック(ポジショニング)
        case Action::Position::OppPenaltyKick:
            printf("Position Opp Penalty Kick \n");
            posOppPenaltyKick(data);
            break;
        // ドロップボール
        case Action::DropBall:
            printf("Drop Ball                 \n");
            dropBall(data);
            break;
        // ゴール
        case Action::MyGoal:
            printf("My Goal !!                \n");
            myGoal(data);
            break;
        // 相手ゴール
        case Action::OppGoal:
            printf("Opp Goal !!               \n");
            oppGoal(data);
            break;
        // コンパス校正
        case Action::CalibCompass:
            calibCompass(data);
            break;
        // リモート
        default:
            remote(data);
            break;
    }
}