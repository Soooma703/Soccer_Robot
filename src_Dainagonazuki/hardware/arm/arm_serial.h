#ifndef __HEADER_ARM_SERIAL__
#define __HEADER_ARM_SERIAL__

#include <musashi.h>
#include "../../musashi_player_base.hpp"

// アームオプション
#define ARM_CLOSE       (0x0000)
#define ARM_LEFT        (0x0001)
#define ARM_RIGHT       (0x0002)
#define ARM_TOP         (0x0004)
#define ARM_ALL         (ARM_LEFT|ARM_RIGHT|ARM_TOP)

// Armクラス
class Arm_Serial : MusashiPlayerBase {
public:
    // コンストラクタとデストラクタ
	Arm_Serial(Config::Manager *pConfig);
    ~Arm_Serial();

    // 外部からアクセスできるメンバ
    int  initialize(void);              // 初期化
    void activate(int command);         // アーム作動
    void finalize(void);                // 終了

private:
    // 外部からアクセスできないメンバ
    MuCOM arm;                          // COM
    int   port, baud;                   // ポート番号, ボーレート
};

#endif