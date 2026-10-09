#ifndef __HEADER_CONSOLE__
#define __HEADER_CONSOLE__

#include <musashi.h>
#include "../data/data.h"

// Consoleクラス
class Console {
public:
    // コンストラクタとデストラクタ
	Console(Config::Manager *pCfg);
    ~Console();

    // 外部からアクセスできるメンバ
    int   initialize(Data &data);       // 初期化
    int   main(Data &data);             // 表示
    void  finalize(void);               // 終了

private:
    // 外部からアクセスできないメンバ
	Config::Manager *pConfig;
	MuConsole con;                      // コンソール
    COORD  lastPosition;                // カーソル位置
};

#endif