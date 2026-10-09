
#ifndef __HEADER_DATA__
#define __HEADER_DATA__

#include "../musashi_player_base.hpp"
#include "../parameter.h"
#include "opencv2/opencv.hpp"
#include <musashi.h>
#include <stdio.h>

// チームの色
#define CYAN                0
#define MAGENTA             1

// ハーフタイム
#define FIRST               0
#define SECOND              1

// ボールの色
#define RED                 0
#define YELLOW              1

// ロボットの番号
#define ID_GOALIE           1
#define ID_PLAYER2          2
#define ID_PLAYER3          3
#define ID_PLAYER4          4
#define ID_PLAYER5          5
#define ID_PLAYER6          6

// ロボットの数
const int MAX_ROBOT_NUM = 6;

// 障害物の数
const int MAX_OBSTACLE_NUM = 8;
const int MAX_WHOLE_OBSTACLE_NUM = 8;

// ベクトル
class Vector : public MuVector {
public:
	Vector();                               // コンストラクタ
	Vector(double x, double y, double z = 0.0);
	virtual ~Vector();                      // デストラクタ
	double z;                               // Z軸
	double norm;                            // ノルム
	double theta;                           // 偏角
};

// 位置
class Position : public MuPoint {
public:
	Position();                             // コンストラクタ
	Position(double x, double y, double angle = 0.0);
	virtual ~Position();                    // デストラクタ
	double z;                               // 高さ
	double angle;                           // 角度
	double confidence;                      // 尤度(自己位置用)
	double conf_log;                        // 尤度生値(ログ用)
};

// 距離・角度
class Polar : public MuPolar {
public:
	Polar();                                // コンストラクタ
	Polar(double distance, double angle);
	virtual ~Polar();                       // デストラクタ
};

// 物体
class Object : public Polar {
public:
	Object();                               // コンストラクタ
	virtual ~Object();                      // デストラクタ
	Position position;                      // 位置
	Vector   speed;                         // 速度
	Polar    raw;                           // 生データ
	double   time;                          // タイマー
};

// 障害物
class Obstacle : public Object {
public:
	Obstacle();                             // コンストラクタ
	~Obstacle();                            // デストラクタ
	int teammate;                           // 味方か?
	int label;                              // ラベル
	int fromTM;
	double width;
};

// 仲間
class Teammate : public Object {
public:
	Teammate();                             // コンストラクタ
	~Teammate();                            // デストラクタ
	int available;                          // 生死確認
	int id;                                 // 番号
	int action;                             // 行動
	int state;                              // 状態
	int role;                               // ロール
	int orders[MAX_ROBOT_NUM];              // ロール指示
	int formation;                          // フォーメーション
	int haveBall;                           // ボール持っているか？
	int pass_state;

	Object   ball;                          // ボール
	Object   center;                        // フィールド中心
	Object   goal;                          // 相手ゴール
	Object   myGoal;                        // 味方ゴール
	Obstacle obstacles[MAX_OBSTACLE_NUM];   // 障害物
};



// ディフェンス用
// 敵（仲間以外の障害物）
class Opponent : public Obstacle {
public:
	Opponent();                             // コンストラクタ
	~Opponent();                            // デストラクタ
	int label;                              // ラベル
	int priority;                           // 優先度（first:1  second;0）
	int haveball;                           // ボール持ってるか
	Position shootblock;                    // シュートブロック位置
	Position second_position;               // First ThreatがDFを抜き去る場合の位置
};



// 直線パラメータ（ax + by + c = 0）
class LineParameter {
public:
	double a;
	double b;
	double c;
};


// コーチボックス
class CoachBox {
public:
	int command;
	Position position;
};

// オドメトリ
class Odometry {
public:
	Odometry();
	~Odometry();
	double velocity;
	double angle;
	double omega;
	double rpm[3];
};

// ハードウェア情報
class HardwareData {
public:
	HardwareData();
	~HardwareData();

	// モータードライバ
	struct MOTORS {
		int enable;
		struct VELOCITIES {
			double vx = 0.0;
			double vy = 0.0;
			double vr = 0.0;
		} command, real, cn, test;
	} motors;

	struct Command {
		double rpm[100];
		struct VELOCITIES_2 {
			double vx = 0.0;
			double vy = 0.0;
			double vr = 0.0;
		} motor;
	}com;

	int motorscurrent[5];
	int TargetMoterRPM[5];
	int MoterRPM[5];
	int MotorSlip[3];

	//// モータードライバ
	//struct FAULHABER {
	//    Vector command;
	//    Vector real;
	//} faulhaber;

	// キッカー
	struct KICKER {
		int power;
		int option;
	} kicker;

	// バリアブルキッカー
	struct VARIABLEKICKER{
		int height;
		int result;
	}variablekicker;

	// サーボスイッチ
	int servo;

	//サーボスイッチ（新型用）
	int servo_switch;

	//フィンガー角度（新型用）
	struct FINGERS {
		struct ANGLES {
			int al;
			int ar;
		} real;
	} fingers;

	// 方位センサ
	double compass;

	// ジャイロセンサ
	double gyro;

	// フィンガー
	int finger;

	// アーム
	int arm;

	// ボールセンサ
	int sensored_ball_distance;
};

// スポイト情報
class Spoit {
public:
	Spoit();
	~Spoit();
	unsigned char y;
	unsigned char u;
	unsigned char v;
};


// attacker ////////////////////////////////////////////////////////////////////////////////////////////
class Attacker  {
public:
	Attacker();                             // コンストラクタ
	~Attacker();                            // デストラクタ
	//基本的な情報
	int situation;                          // situation（つめ、くずし、しかけ、組み立て）
	int attacker_state;                     //attackerの状態（シュート、パス、ドリブル、キープ）
	double probability;                        //確率
	double distance;                        //targetの距離
	double angle;                           //進行方向
	Position positon;                       //targetの座標(X,Y),ターゲットまでの絶対角(ANGLE)

	//蹴ったら一時停止する用のフラグ
	//passをした相手にパスを伝えるためのフラグ

	int shoot_line_available;               //シュートコースがあるか //0: 不可能　1:左　2：右

	int kick_flag;                          //キックしたかのフラグ
	//passの通信用
	int pass_target_role;                        //passする人のポジション

	//ルール
	int pass_received;                          //passが完了しているかのフラグ
	int dribble_range_flag;              //3mのフラグ
	
};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////


//class Click : public CvPoint{
//public:
//	Click();
//	~Click();
//};

// データクラス
class Data : MusashiPlayerBase {
public:
	// コンストラクタとデストラクタ
	Data(Config::Manager *pConfig);
	~Data();

	Config::Manager *pConfig;

	// 番号
	int id;

	// オプション
	int debug;                              // デバッグモード   (0:RELEASE 1:DEBUG)
	int color;                              // 自チームの色     (0:CYAN    1:MAGENTA)
	int ball_color;                         // ボールの色       (0:RED     1:YELLOW)
	int half;                               // 前半・後半       (0:FIRST   1:SECOND)

	// 状態
	int action;                             // 現在の行動   (Action::InPlay, Action::Stop, ...)
	int state;                              // 現在の状態   (State::SetPlay::NotReady, State::SetPlay::Ready, ...)
	int role;                               // 現在のロール (Role::Alpha, Role::Beta, ...)
	int lastAction;                         // 過去の行動
	int lastState;                          // 過去の状態
	int lastRole;                           // 過去のロール
	int O_state;

	int ballget;							//ボールゲット状態（ボールゲットで回転速度の制限をかけるため）
	int pass_state;                         // pass行動の状態
	int choice_area;

	// ロール指令
	int orders[MAX_ROBOT_NUM];

	// 位置・距離・角度
	Position position;                      // 自己位置
	Vector   speed;                         // 自己速度
	Position moveto_position;				// movetoの目標位置
	Object   ball;                          // ボール
	Object   goal;                          // 相手ゴール
	Object   myGoal;                        // 味方ゴール
	Object   center;                        // フィールド中心
	Polar    greenMoment;                   // 緑の重心
	Position haveball_position;             // haveballした時のボール位置

	Position first_shootblock;              //最も近い敵のシュートブロック位置
	Position second_shootblock;             //2番目に近い敵のシュートブロック位置
	Position BlockShootline;                //チャレンジDFのシュートブロック位置
	Position second_shootblock_Cover;       //2番目に近い敵のシュートブロック位置(カバー)
	Position second_Cover;			        //2番目に近い敵のカバー位置


	Object   passdeg;
	Object   dribble_goal;
    // 障害物
    Obstacle obstacles[MAX_WHOLE_OBSTACLE_NUM];

    // チーム情報
    Teammate teammates[MAX_ROBOT_NUM];

    // コーチボックス
    CoachBox coachBox;

    // オドメトリ
    Odometry odometry;

    // ハードウェア
    HardwareData hardware;

	// スポイト
	Spoit spoit;

	Attacker attacker;

	// マウスクリック座標
	//Click click_pos;
	CvPoint click_pos;

	//パス用のデータ
	double enemy_x;  //敵分布　x座標
	double enemy_y;  //敵分布　y座標

	double pass_loc_x;  //パス目標地点x
	double pass_loc_y;  //パス目標地点y

	double pass_loc_beta_x;   //betaのパスの受け取り位置x
	double pass_loc_beta_y;   //betaのパスの受け取り位置y
	double pass_loc_gamma_x;  //gammaのパスの受け取り位置x
	double pass_loc_gamma_y;  //gammaのパスの受け取り位置y

	double time1, time2, time3, time4, time5, time6, time7;//計測用の時間変数

	//ここまで

    // その他
    int    formation;                       // フォーメーション
    int    battery;                         // PCバッテリー残量 [%]
	int    haveBall;                        // ボール持ってる
	
	
	int team_haveball_role;              //チームの中でhaveballしている人のポジション
	int team_haveball_id ;
	int team_nearestball_role;           //チームの中で一番近い人のポジション；
	int team_nearestball_id ;
	int team_nearestball2nd_role;
	int team_nearestball2nd_id;
	int team_receiver_role;
	int team_receiver_id;
	//int last_player;
	//int now_player;

    double loopTime;                        // 処理時間 [ms]
	double SRloopTime;						// SRスレッド処理時間[ms]
	double WifiSRloopTime;					// Wifi送受信スレッド処理時間[ms]

	double looptime_hardware_recv;           // 処理時間 [ms]
	double looptime_behavior_main;           // 処理時間 [ms]
	double looptime_hardware_send;           // 処理時間 [ms]
	double looptime_vision_main;             // 処理時間 [ms]
	double looptime_comm_send;               // 処理時間 [ms]
	double looptime_console_main;            // 処理時間 [ms]
	double looptime_recv_ballsensor;         // 処理時間 [ms]

	int    passpractice_state;

	double localizationTime;				//自己位置推定の処理時間[sec]
	int    PMflag;

	//minamizaki 
	int receiver;                           //receiverのrole格納用
	// 白線情報用(Vision内とは別)
	Polar lines[144];

	// DFに関するパラメータ
	// block & cover
	int df_role; // 0 : initial  1 : firstDF  2 : secondDF
	Opponent opponents[MAX_OBSTACLE_NUM]; // 敵ロボット（味方以外の障害物）
	int mates_num; // 仲間の数(自分、ゴーリー、文理大ロボット除く)
	int opp_num;
	int myarea_opp_num;

	Teammate buddy; // DF相方の情報（ディフェンステスト　ログ出力用）
	// ここまで
};

// 状態
namespace State {
    const int Init          = 0;            // 初期化
    namespace InPlay {
        const int NotReady  = 1;            // まだだよ
        const int Ready     = 2;            // 準備OK
        const int ReStart   = 3;            // リスタート
        const int TimeOver  = 4;            // 時間切れ
		const int SetReceive = 9;            // pass取れるよ
		const int PassFinish = 10;            // pass出せるよ
    }
    namespace SetPlay {
        const int NotReady  = 5;            // まだだよ
        const int Ready     = 6;            // 準備OK
        const int ReStart   = 7;            // リスタート
        const int TimeOver  = 8;            // 時間切れ
    }
}

// ロール
namespace Role {
    const int Init      = 0;                // 初期化
    const int Alpha     = 1;                // α
    const int Beta      = 2;                // β
    const int Gamma     = 3;                // γ
    const int Delta     = 4;                // δ
    const int Goalie    = 5;                // goalie
}

// 行動（全40種）君は全部覚えられるかな？
namespace Action {
    const int Stop                  = 0;
    const int Start                 = 1;
    const int InPlay                = 2;
    namespace Position {
        const int MyKickOff         = 3;
        const int MyFreeKick        = 4;
        const int MyThrowIn         = 5;
        const int MyGoalKick        = 6;
        const int MyCornerKick      = 7;
        const int MyPenaltyKick     = 8;
        const int OppKickOff        = 9;
        const int OppFreeKick       = 10;
        const int OppThrowIn        = 11;
        const int OppGoalKick       = 12;
        const int OppCornerKick     = 13;
        const int OppPenaltyKick    = 14;
		const int Position1			= 42;
		const int Position2			= 43;
		const int Position3         = 44;
		const int Position4         = 45;
		const int PassPractice      = 46;
		const int Demo              = 47;
		const int GameFuroOffence   = 50;
		const int GameFuroDefence   = 51;

    }
    namespace Run {
        const int MyKickOff         = 15;
        const int MyFreeKick        = 16;
        const int MyThrowIn         = 17;
        const int MyGoalKick        = 18;
        const int MyCornerKick      = 19;
        const int MyPenaltyKick     = 20;
        const int OppKickOff        = 21;
        const int OppFreeKick       = 22;
        const int OppThrowIn        = 23;
        const int OppGoalKick       = 24;
        const int OppCornerKick     = 25;
        const int OppPenaltyKick    = 26;
		const int PassPractice      = 48;
		const int Demo              = 49;
		const int GameFuroOffence   = 52;
		const int GameFuroDefence   = 53;
    }
    const int DropBall              = 27;    
    const int MyGoal                = 28;
    const int OppGoal               = 29;
    const int Parking               = 30;
    namespace Remote {
        const int Go                = 31;
        const int Back              = 32;
        const int Left              = 33;
        const int Right             = 34;
        const int TurnLeft          = 35;
        const int TurnRight         = 36;
        const int GoTo              = 37;
    }
    const int CalibCompass          = 38;
    const int CalibDistance         = 39;
	const int CalibBall				= 40;
	const int CalibBallDistance     = 41;
}

namespace OffenceState{
	const int inplay_My                             = 1;
	const int inplay_Nonill                         = 2;
	const int inplay_Ill_Att                        = 3;
	const int inplay_Ill_Def                        = 4;
	const int inplay_Ill_Fie                        = 5;
	const int inplay_O_D                            = 6;
	const int inplay_Alpha                          = 7;
	const int inplay_Beta                           = 8;
	const int inplay_Gamma                          = 9;
	const int inplay_Delta                          = 10;
	const int offence_Beta                          = 11;
	const int offence_Restart                       = 12;
	const int offence_Pass                          = 13;
	const int offence_DropBall                      = 14;
	const int offence_NonBall                       = 15;
	const int offence_HaveBall                      = 16;
	const int offence_NonHaveBall                   = 17;
	const int move_moveto                           = 18;
	const int dribble_turn                          = 19;
	const int dribble_gotogoal                      = 20;
	const int dribble_case1                         = 21;
	const int dribble_case2                         = 22;
	const int dribble_case3                         = 23;
	const int dribble_case4                         = 24;
	const int dribble_case5                         = 25;
	const int dribble_default                       = 26;
	const int dribble_height1                       = 27;
	const int dribble_height2                       = 28;
	const int dribble_height3                       = 29;
	const int dribble_height4                       = 30;
	const int dribble_height5                       = 31;
	const int dribble_height6                       = 32;
	const int dribble_height7                       = 33;
	const int dribble_shootcount                    = 34;
	const int dribble_shoot                         = 35;
	const int ballget_BallGet                       = 36;
	const int defence_case0                         = 37;
	const int defence_case1                         = 38;
	const int defence_case2                         = 39;
	const int defence_case3                         = 40;
	const int defence_challenge_cover_NonMyarea_Opp = 41;
	const int defence_challenge_cover_Myarea_Opp    = 42;
	const int defence_func_gotoDFHomePos            = 43;
	const int defence_challenge                     = 44;
	const int defence_cover_defence                 = 45;
	const int support_defence                       = 46;
	const int support_NonBall                       = 47;
	const int support_Ball                          = 48;
	const int support_cover_for_Pass                = 49;
	const int support_NearBall                      = 50;
	const int support_BallGet                       = 51;
	const int support_FarBall                       = 52;
	const int move_moveto_forballget                = 53;
	const int inplay_Opp                            = 54;
	const int A                            = 55;
	const int B = 56;
	const int C = 57;
	const int D = 58;
	const int E = 59;
	const int F = 60;
}

#endif
