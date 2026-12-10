#ifndef __HEADER_BEHAVIOR__
#define __HEADER_BEHAVIOR__

#include "musashi_behavior/world_model.hpp"
#include "./v2/v2_memory.h"

#ifdef MUSASHI_BEHAVIOR_CORE
// Legacy code prints every cycle; send it to a switchable sink instead.
#define printf ::musashi_behavior::behavior_printf
#endif

namespace musashi_behavior
{

// 最大速度 [m/s]
// 2026-12-10: 1.5x (2.0 -> 3.0) at the user's request; top MSL teams reach 3.1-3.4 m/s on video
const double MAX_VELOCITY = 3.0;/// 2.0;// 1.5;// 4.0;// 4.0;//2.0

// 最大角速度 [rad/s]
// 2026-12-10: 1.5x (1.5 pi -> 2.25 pi) at the user's request
const double MAX_OMEGA = M_PI*2.25; //M_PI*1.5;// M_PI;// 2.0;// 3.0;//4.0

// 最大加速度 [m/s^2]
const double MAX_LINEAR_ACC = 3.0;// 3.0;//4.0

// 最大角加速度 [rad/s^2]
const double MAX_ANGULAR_ACC = 3.0;// 3.0;//6.0//3.5//5.5//15.0www

// セットプレイ用障害物検知範囲
const double SERCH_RANGE = M_PI / 12;

// ホームポジション
const double ALPHA_HOME_POSITION_X = 1.0;	    // |                  |
const double ALPHA_HOME_POSITION_Y = 0.0;		// |------------------|
const double BETA_HOME_POSITION_X = -3.0;		// |        α		  |
const double BETA_HOME_POSITION_Y = 0.0;		// |        ▼		  |
const double GAMMA_HOME_POSITION_X = -6.0;		// |        β         |
const double GAMMA_HOME_POSITION_Y = 1.0;		// |        ▼         |
const double DELTA_HOME_POSITION_X = -6.0;		// |    δ▼	   ▼γ 	  |
const double DELTA_HOME_POSITION_Y = -1.0;		// |      ______      |
const double EPSHILON_HOME_POSITION_X = -3.0;   // |      |  ▼ε|      |
const double EPSHILON_HOME_POSITION_Y = 0.0;	//  ------------------

//const double ALPHA_HOME_POSITION_X = -1.5;   // |                  |
//const double ALPHA_HOME_POSITION_Y = 3.0;   // |------------------|
//const double BETA_HOME_POSITION_X = -1.5;   // |    α      β    |
//const double BETA_HOME_POSITION_Y = -3.0;   // |    ▼  δ  ▼    |
//const double GAMMA_HOME_POSITION_X = -3.5;   // |        ▼        |w
//const double GAMMA_HOME_POSITION_Y = 0.0;   // |        γ        |
//const double DELTA_HOME_POSITION_X = -6.0;   // |        ▼        |
//const double DELTA_HOME_POSITION_Y = 0.0;   // |      ______      |
//const double 3 = -8.0;   // |     |  ▼ε|     |
//const double EPSHILON_HOME_POSITION_Y = 0.0;   //  ------------------

// 回避フラグ
#define MOVE_AVOID_OBSTACLE         (0x0001)    // 障害物を避ける
#define MOVE_AVOID_OBSTACLE_1M      (0x0002)    // 障害物を避ける(1m)
#define MOVE_AVOID_BALL             (0x0010)    // ボールを避ける
#define MOVE_AVOID_BALL_1M          (0x0020)    // ボールを避ける(1m)
#define MOVE_AVOID_BALL_2M          (0x0040)    // ボールを避ける(2m)
#define MOVE_AVOID_BALL_3M          (0x0080)    // ボールを避ける(3m)
#define MOVE_AVOID_GOAL_AREA        (0x0100)    // ゴールエリアを避ける
#define MOVE_AVOID_PENALTY_AREA     (0x0200)    // ペナルティエリアを避ける
#define MOVE_AVOID_OUT_OF_FIELD     (0x0400)    // フィールド外を避ける
#define MOVE_AVOID_BALL2OBS         (0x1000)    // ボールと障害物間を避ける
#define MOVE_AVOID_MY_SETPLAY       (MOVE_AVOID_OBSTACLE|MOVE_AVOID_BALL|MOVE_AVOID_BALL_2M|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_OUT_OF_FIELD)
#define MOVE_AVOID_OPP_SETPLAY      (MOVE_AVOID_OBSTACLE|MOVE_AVOID_BALL|MOVE_AVOID_BALL_3M|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_OUT_OF_FIELD)

//セットプレースタート時のプログラム待機時間を設定(ミリ秒単位)
#define DELAY_TIME 1000
#define DELAY_TIME_FOR_WAIT_BETA 2000



// pass behavior 条件
const double passtarget_ang = 15; //パスの可能範囲の条件[deg]
const double obs_distance = 1.0;/*3.0;*/  //パス行動をする条件（障害物までの距離）

//attack_model 
static int cick_flag;

struct Shootpoint_t { //シュートポイント

	double x;
	double y;
	double angle;
	int height;
	int power;

};

// Behaviorクラス
class Behavior {
public:
	// コンストラクタとデストラクタ
	Behavior();
	// Tunables formerly read from player.ini [BEHAVIOR].
	void set_have_ball(double distance_m, double angle_rad) { haveBall.distance = distance_m; haveBall.angle = angle_rad; }
	~Behavior();

	// 初期化
	int initialize(Data &data);

	// メイン処理
	int main(Data &data);

	// 終了
	void finalize(void);

	//変数
	// (Config::Manager removed: parameters come from ROS)

	Attacker winner;
	Attacker tume;
	Attacker kuzushi[MAX_ROBOT_NUM];
	Attacker kumitate;
	int pass_available_id[MAX_ROBOT_NUM];
	int Last_Player;
	int Now_Player;
	Position haveball_position;
	int Dif_Offchange = 0;  //moeko20180828

private:
	// メンバ変数
	double illegalTime;
	double runStart, posStart;
	Polar  haveBall;
	HardwareData hardware;
	struct Shootpoint_t shootpoints[7]; //シュートポイント0717aoyama

	///// 移動/////

	// Behavior::move(速度, 方向, 角速度)
	// 速度(m/s)、進行方向(rad)、角速度(rad/sec)で移動
	// 戻り値 なし
	void move(double velocity, double angle, double omega);

	int  moveto(Data &data, Position &target, int flag = 0);
	int  moveto(Data &data, double x, double y, double r = 0.0, int flag = 0);
	int moveto_forballget(Data &data, Position &target, int flag = 0);
	int  moveto_forballget(Data &data, double x, double y, double r = 0.0, int flag = 0);
	int moveto_forballget_avi(Data &data, double x, double y, double r = 0.0, double v = 3.0, int flag = 0);
	int  moveto_subtarget(Data &data, double x, double y, double r = 0.0, int flag = 0);
	void turnAroundPoint(Data &data, MuPoint center, MuPolar target);
	void turnAroundBall(Data &data, double target_angle);
	void stop(void);

	int turnAroundBall_for_pass(Data &data, double target, double degree = 2.0f);

	///// 移動/////

	// ホームポジション
	int home(Data &data, int flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_BALL);

	// 行動選択
	void choice(Data &data);

	// 行動実行
	void run(Data &data);

	// ロール選択
	int inPlayRank(Data &data);
	int setPlayRank(Data &data);
	int getInPlayRole(Data &data);
	int getSetPlayRole(Data &data);
	int getDefaultRole(Data &data);

	// チェック
	int checkHaveBall(Data &data);
	int checkNearestBall(Data &data);
	int checkNearestMoveBall(Data &data);
	int checkNearBall(Data &data);
	int checkMoveBall(Data &data);
	int checkTeamHaveBall(Data &data);
	int checkTeamNearBall(Data &data, double threshold1 = 0.5, double threshold2 = 2.0);

	// ボールゲット
	void ballGet(Data &data);
	void ballGet_Side(Data &data);
	void ballGet_Defence(Data &data);

	// カバー
	void cover(Data &data);
	void cover_for_pass(Data &data);

	// ドリブル
	void dribble(Data &data);
	void dribble_for_pass(Data &data);
	void dribble_experience(Data &data);

	//パス
	int pass(Data &data);

	// 回避
	void avoid(Data &data, double &velocity, double &angle, double &omega);
	void avoid_with_ball(Data &data, double &velocity, double &angle, double &omega);
	void avoid_without_ball(Data &data, double &velocity, double &angle, double &omega);

	// チェックポイント（試験用）
	void CheckPoint(Data &data);

	// インプレイ
	void inPlay(Data &data);

	// オフェンス
	void offence(Data &data);
	void offence_simple(Data &data);
	
	// サポート
	void support(Data &data);

	// ディフェンス
	void defence(Data &data);
	

	///////////攻撃モデル////////////
	//攻撃///////////////////////////

#define TUME     1
#define KUZUSHI  2
#define SHIKAKE  3
#define KUMITATE 4
#define ATTACKER_STATE_SHOOT   1
#define ATTACKER_STATE_PASS    2
#define ATTACKER_STATE_DRIBBLE 3
#define ATTACKER_STATE_KEEP    4
#define DRIBLE_RANGGE                  3.5 //ドリブル可能距離

#define LINERSHOOT_RANGE_DISTANCE_MAX 11.0 //シュート最大範囲　ゴールからハーフラインまでの最大距離（対角線）
#define LINERSHOOT_RANGE_ANGLE_MAX    90.0 //角度の1/10シュート最大範囲　最大角度（deg）
#define LINERSHOOT_RANGE_DISTANCE     10.0 //評価値の係数
#define LINERSHOOT_RANGE_ANGLE        2*LINERSHOOT_RANGE_ANGLE_MAX //評価値の係数a 角度の1/10

#define RECEIVE_GOOD_DISTANCE 3.0
#define SHOOT_LIMIT_OPP_ANGLE         40.0 //前方どのくらいの角度の敵を対象にするか
#define SHOOT_LIMIT_OPP_DISTANCE       3.0
#define ROBOT_HALF_WIDTH 0.5 //ロボットの幅

#define OPPROBOT_VELOCITY 3.0
#define BALL_PASS_SPEED   4.0
#define BUILDUP_RANGE_DISTANCE_MAX 11.0  //ビルドアップを行う距離（mygoalからの距離）


#define LOOPSHOOT_Y 3.0          //loopshoot_area
#define LOOPSHOOT_RANGE_ANGLE 60 //loopshoot_area
//パスを受けたかの判断
#define ATTACKER   1
#define RECEIVER   2
#define FOLLOWER   3
#define CHALLENGER 4
#define COVER      5



	////変数
	//Attacker winner;
	//Attacker tume;
	//Attacker kuzushi[MAX_ROBOT_NUM];
	//Attacker kumitate;
	//int pass_available_id[MAX_ROBOT_NUM];
	//int Last_Player;
	//int Now_Player;
	//Position haveball_position;

	//関数
	void attacker_model(Data &data);
	void attacker_model_function(Data &data);

	void attacker_function_TUME(Data data);
	void attacker_function_KUZUSHI(Data data);
	void attacker_function_SHIKAKE(Data data);
	void attacker_function_KUMITATE(Data data);


	void attacker_TUME(Data data);
	void attacker_KUZUSHI(Data &data);
	void attacker_SHIKAKE(Data &data);
	void attacker_KUMITATE(Data &data);

	void attacker_positioning(Data &data);

	//部品
	//部品
	void attacker_aim_kick(Data &data, int kicker_power, int kicker_height);
	int attacker_aim_turnAroundBall(Data &data, double target_angle);
	void checkTeamHaveBall_target(Data &data);
	void checkTeamNearBall_target(Data &data);
	void checkTeam2ndNearBall_target(Data &data);
	int check_now_player(Data data);
	int check_dribble_range(Data data);
	int check_pass_received(Data data);
	void check_pass_available_id(Data data);
	int check_shoot_line(Data data);
	double check_shoot_probability(Data data, double distance, double angle);
	int check_loose_ball(Data data);
	void check_player(Data data, int now_player);
	int check_plusMoveBall(Data &data);
	int check_touchBall(Data &data);
	double check_buildup_probability(Data data, double distance);


	void attacker_init(Data data);
	void attacker_write(Attacker attacker);
	//守備
	void defender_positioning(Data &data);



	// デフォルトのディフェンス（2016ジャパンオープンまでのディフェンス）
	void defence_default(Data &data);

	// 敵の攻撃にかかる時間を計算
	double getAttackTime(Data &data, Opponent opp);
	// 敵の位置からシュート脅威度を計算
	double getShootThreat(Data &data, Position opp, Position opp_first);
	// 敵との位置関係から味方のシュートブロック貢献度を計算
	double getShootContribution(Data &data, Opponent opp, Position p_mate);
	// 敵との位置関係から味方のパスブロック貢献度を計算
	double getPassContribution(Data &data, Opponent opp, Position p_mate);
	// シュートブロック時の敵との間隔を計算
	double getBlockDistance(Data &data, Position ps);

	// チャレンジ＆カバーDF
	void challenge_cover(Data &data);
	void challenge(Data &data, Teammate buddy);
	void cover_defence(Data &data, Teammate buddy);

	Position getCoverPos(Data &data, Opponent opp_first, Opponent opp_second);
	Position getDribbleCover(Data &data, Opponent opp_first, Opponent opp_second);
	Position getPassCover(Data &data, Opponent opp_first, Opponent opp_second, Position Cover);
	Position getSpaceCover(Data &data, Teammate buddy, Opponent opp_first, Opponent opp_second);
	int checkPassCut(Data &data, Position cover, Position p_cover);
	int checkOpponentPass(Data &data, Opponent opp_first, Opponent opp_second);

	// ラインブロックディフェンス（2016世界大会のディフェンス）
	void blockDefence(Data &data);

	// インプレイ時のDFホームポジションへ移動
	void gotoDFHomePos(Data &data);

	// 敵のシュートラインをブロックする移動地点を算出
	Position BlockShootline(Data &data, Position ps, double r);
	// 敵のパスラインをブロックする移動地点を算出
	Position BlockPassline(Data &data, Position pp, Position pr, double r);

	// 直線パラメータを導出
	LineParameter getLineParameter(Position p0, Position p1);
	// 4点からベクトルの内積を計算
	double getDotFromPoint(Position a1, Position a2, Position b1, Position b2);
	// 4点から2直線間の角度を算出
	double getAngleFromPoint(Position a1, Position a2, Position b1, Position b2);
	// ある位置から直線までの移動距離を計算
	double getDistanceToLine(Position p0, LineParameter line);
	// ディフェンス　ここまで

	// ゴーリー
	void goalieRun(Data &data);
	void goalieInPlay(Data &data);
	void goalieSetPlay(Data &data);

	// ----- Ver2 tactics (src/core/v2) -----
	V2Memory v2;
	void v2Run(Data &data);                       // in play, field player or goalie
	void v2SetPlayExit(Data &data);               // a restart is over once the ball moved
	void v2FieldPlayer(Data &data, const V2World &w);
	void v2Goalie(Data &data, const V2World &w);
	void v2Attacker(Data &data, const V2World &w);
	void v2GoTo(Data &data, const V2World &w, V2Vec target, double heading, double vmax,
	            bool avoid_ball);
	void v2Kick(Data &data, int power);

	// リモート
	void remote(Data &data);

	// キャリブレーション
	void calibCompass(Data &data);
	//void calibDistance(Data &data);

	// キックオフ
	void runMyKickOff(Data &data);
	void posMyKickOff(Data &data);
	void runOppKickOff(Data &data);
	void posOppKickOff(Data &data);

	// フリーキック
	void runMyFreeKick(Data &data);
	void posMyFreeKick(Data &data);
	void runOppFreeKick(Data &data);
	void posOppFreeKick(Data &data);

	// ゴールキック
	void runMyGoalKick(Data &data);
	void posMyGoalKick(Data &data);
	void runOppGoalKick(Data &data);
	void posOppGoalKick(Data &data);

	// コーナーキック
	void runMyCornerKick(Data &data);
	void posMyCornerKick(Data &data);
	void runOppCornerKick(Data &data);
	void posOppCornerKick(Data &data);

	// スローイン
	void runMyThrowIn(Data &data);
	void posMyThrowIn(Data &data);
	void runOppThrowIn(Data &data);
	void posOppThrowIn(Data &data);

	// ペナルティキック
	void runMyPenaltyKick(Data &data);
	void posMyPenaltyKick(Data &data);
	void runOppPenaltyKick(Data &data);
	void posOppPenaltyKick(Data &data);

	// ドロップボール
	void dropBall(Data &data);

	// ゴール
	void myGoal(Data &data);
	void oppGoal(Data &data);

	//人間ロボット共生サッカーデモ_20180818_富永
	void runPassPractice(Data &data);
	void posPassPractice(Data &data);
	void runDemo(Data &data);
	void posDemo(Data &data); 
	void runGameFuroOffence(Data &data);
	void posGameFuroOffence(Data &data);
	void runGameFuroDefence(Data &data);
	void posGameFuroDefence(Data &data);
};

}  // namespace musashi_behavior
#endif