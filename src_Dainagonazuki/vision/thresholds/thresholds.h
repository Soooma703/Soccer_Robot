//武藤プログラム導入ver　2018/04/25

#ifndef __HEADER_THRESHOLDS__
#define __HEADER_THRESHOLDS__

#include <musashi.h>
#include "../../config_manager.hpp"
#include "opencv2/opencv.hpp"

// Thresholdsクラス
class Thresholds
{
public:
	// コンストラクタとデストラクタ
	Thresholds(Config::Manager *pCfg);
	~Thresholds();

	void finalize();
	void update_params(bool overwrite = false);

	Config::Manager *pConfig;

	// 赤
	int maxRedY, minRedY;
	int maxRedU, minRedU;
	int maxRedV, minRedV;
	int maxRedH, minRedH;
	int maxRedL, minRedL;
	int maxRedS, minRedS;

	// 黄
	int maxYellowY, minYellowY;
	int maxYellowU, minYellowU;
	int maxYellowV, minYellowV;
	int maxYellowH, minYellowH;
	int maxYellowL, minYellowL;
	int maxYellowS, minYellowS;

	// 青
	int maxBlueY, minBlueY;
	int maxBlueU, minBlueU;
	int maxBlueV, minBlueV;
	int maxBlueH, minBlueH;
	int maxBlueL, minBlueL;
	int maxBlueS, minBlueS;

	// 緑
	int maxGreenY, minGreenY;
	int maxGreenU, minGreenU;
	int maxGreenV, minGreenV;
	int maxGreenH, minGreenH;
	int maxGreenL, minGreenL;
	int maxGreenS, minGreenS;

	// 白
	int maxWhiteY, minWhiteY;
	int maxWhiteU, minWhiteU;
	int maxWhiteV, minWhiteV;
	int maxWhiteH, minWhiteH;
	int maxWhiteL, minWhiteL;
	int maxWhiteS, minWhiteS;

	// 黒
	int maxBlackY, minBlackY;
	int maxBlackU, minBlackU;
	int maxBlackV, minBlackV;
	int maxBlackH, minBlackH;
	int maxBlackL, minBlackL;
	int maxBlackS, minBlackS;

	// マゼンタ
	int maxMagentaY, minMagentaY;
	int maxMagentaU, minMagentaU;
	int maxMagentaV, minMagentaV;
	int maxMagentaH, minMagentaH;
	int maxMagentaL, minMagentaL;
	int maxMagentaS, minMagentaS;

	// サイアン
	int maxCyanY, minCyanY;
	int maxCyanU, minCyanU;
	int maxCyanV, minCyanV;
	int maxCyanH, minCyanH;
	int maxCyanL, minCyanL;
	int maxCyanS, minCyanS;

	//minami20170720_whiteblance
	int whitebalance_red, whitebalance_green, whitebalance_blue;

};

#endif