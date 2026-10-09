#ifndef __HEADER_COMMUNICATION__
#define __HEADER_COMMUNICATION__

#include <wii.h>
#include "../data/data.h"

// オプション
#define COMM_SERVO_LINK     0   // サーボ連動 (0:OFF 1:ON)

// IPアドレス・ポート番号
#define PORT_NO         12536
//#define MULTI_ADDR      "224.1.3.101"       // マルチキャストアドレス
#define MULTI_ADDR      "224.16.32.44"       // マルチキャストアドレス
#define COCKPIT_ADDR1   "172.16.44.10"      // CoachBox
#define COCKPIT_ADDR2   "172.16.44.11"      // CoachBox
#define P1_ADDR         "172.16.44.1"       // 1号機
#define P2_ADDR         "172.16.44.2"       // 2号機
#define P3_ADDR         "172.16.44.3"       // 3号機
#define P4_ADDR         "172.16.44.4"       // 4号機
#define P5_ADDR         "172.16.44.5"       // 5号機
#define P6_ADDR         "172.16.44.6"       // 6号機

// 
namespace COACH_Command
{
    const int Welcome = 00;
    const int Start = 10;
    const int Stop = 11;
    const int First = 20;
    const int Second = 21;

    const int KickoffM = 30;
    const int KickoffC = 40;
    const int ThrowinM = 31;
    const int ThrowinC = 41;
    const int CornerKickM = 32;
    const int CornerKickC = 42;
    const int GoalKickM = 33;
    const int GoalKickC = 43;
    const int FreeKickM = 34;
    const int FreeKickC = 44;
    const int PenaltyM = 35;
    const int PenaltyC = 45;
    const int GoalM = 36;
    const int GoalC = 46;
    const int DropBall = 55;
    const int CalibCompass = 66;
}

// 通信データ
struct COMMDATA {
    struct POLAR {
        float16 distance;
        float16 angle;
    };
    struct POSITION {
        float16 x;
        float16 y;
        float16 angle;
        float16 confidence;
    };
    struct VECTOR {
        float16 x;
        float16 y;
    };
    char     id;
    char     color;
    char     action;
    char     state;
    char     role;
    char     formation;
    char     haveBall;
    char     orders[MAX_ROBOT_NUM];
    char     battery;
    POSITION position;
    VECTOR   speed;
    POLAR    ball;
    POLAR    obstacles[MAX_OBSTACLE_NUM];
};

// Communicationクラス
class Communication {
public:
    // コンストラクタとデストラクタ
	Communication(Config::Manager *pCfg);
    ~Communication();

    // 初期化
    int initialize(Data &data);

    // 受信
    int recv(Data &data);

    // 送信
    int send(Data &data);

    // 終了
    void finalize(void);

private:
    // 外部からアクセスできないメンバ
	Config::Manager *pConfig;
	char name[8];                       // IP名("PC1","PC2", ...)
    MuUDPSocket sock;                   // ソケット
    int wiimote(Data &data);            // Wiiリモコン
};

#endif