#include "./arm_serial.h"

// --------------------------------------------------------------------------
// Arm_Serial::Arm_Serial()
// コンストラクタです。Armクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Arm_Serial::Arm_Serial(Config::Manager *pConfig) : MusashiPlayerBase(pConfig)
{
    // ポート
	port = pConfig->find_or_init("ARM_SERIAL", "PORT", 10, "");
	baud = pConfig->find_or_init("ARM_SERIAL", "BAUD", 9600, "");
}

// --------------------------------------------------------------------------
// Arm_Serial::~Arm_Serial()
// デストラクタです。Armクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Arm_Serial::~Arm_Serial()
{
}

// --------------------------------------------------------------------------
// Arm_Serial::initialize(引数なし)
// 初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Arm_Serial::initialize(void)
{
    printf("Init. Arm...");

    // ポートを開く
    if (!arm.open(port, baud)) return 0;

    // 完了
    printf("OK!\n");

    return 1;
}

// --------------------------------------------------------------------------
// Arm::activate(指令)
// アームを動作させる
// 戻り値 なし
// --------------------------------------------------------------------------
void Arm_Serial::activate(int command)
{
    if (command & ARM_LEFT)  arm.send("L\n");     // 左
    if (command & ARM_RIGHT) arm.send("R\n");     // 右
    if (command & ARM_TOP)   arm.send("U\n");     // 上
}

// --------------------------------------------------------------------------
// Arm::finalize(引数なし)
// 終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Arm_Serial::finalize(void)
{
    printf("Arm...");

    // 閉じる
    arm.close();

    printf("Closed.\n");
}