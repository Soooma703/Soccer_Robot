//武藤プログラム導入ver　2018/04/25

#include "./thresholds.h"

// --------------------------------------------------------------------------
// Thresholds::Thresholds()
// コンストラクタです。Thresholdsクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Thresholds::Thresholds(Config::Manager *pCfg)
{
	pConfig = pCfg;

	// 初期値
	maxRedY = 0;
	minRedY = 0;
	maxRedU = 255;
	minRedU = 0;
	maxRedV = 0;
	minRedV = 0;
	maxRedH = 0;
	minRedH = 0;
	maxRedL = 255;
	minRedL = 0;
	maxRedS = 0;
	minRedS = 0;
	maxYellowY = 255;
	minYellowY = 0;
	maxYellowU = 255;
	minYellowU = 0;
	maxYellowV = 255;
	minYellowV = 0;
	maxYellowH = 88;
	minYellowH = 0;
	maxYellowL = 255;
	minYellowL = 40;
	maxYellowS = 0;
	minYellowS = 0;
	maxBlueY = 0;
	minBlueY = 0;
	maxBlueU = 255;
	minBlueU = 0;
	maxBlueV = 0;
	minBlueV = 0;
	maxBlueH = 0;
	minBlueH = 0;
	maxBlueL = 255;
	minBlueL = 0;
	maxBlueS = 0;
	minBlueS = 0;
	maxGreenY = 255;
	minGreenY = 0;
	maxGreenU = 95;
	minGreenU = 0;
	maxGreenV = 255;
	minGreenV = 0;
	maxGreenH = 0;
	minGreenH = 0;
	maxGreenL = 255;
	minGreenL = 40;
	maxGreenS = 0;
	minGreenS = 0;
	maxWhiteY = 255;
	minWhiteY = 190;
	maxWhiteU = 255;
	minWhiteU = 0;
	maxWhiteV = 255;
	minWhiteV = 0;
	maxWhiteH = 0;
	minWhiteH = 0;
	maxWhiteL = 255;
	minWhiteL = 160;
	maxWhiteS = 0;
	minWhiteS = 0;
	maxBlackY = 0;
	minBlackY = 0;
	maxBlackU = 255;
	minBlackU = 0;
	maxBlackV = 255;
	minBlackV = 0;
	maxBlackH = 0;
	minBlackH = 0;
	maxBlackL = 0;
	minBlackL = 0;
	maxBlackS = 0;
	minBlackS = 0;
	
	//minamizaki20170712
	maxCyanY = 255;
	minCyanY = 135;
	maxCyanU = 120;
	minCyanU = 0;
	maxCyanV = 252;
	minCyanV = 86;
	maxCyanH = 203;
	minCyanH = 0;
	maxCyanL = 0;
	minCyanL = 0;
	maxCyanS = 0;
	minCyanS = 0;

	//minamizaki20170608
	maxMagentaY = 0;
	minMagentaY = 0;
	maxMagentaU = 52;
	minMagentaU = 0;
	maxMagentaV = 0;
	minMagentaV = 0;
	maxMagentaH = 0;
	minMagentaH = 0;
	maxMagentaL = 0;
	minMagentaL = 0;
	maxMagentaS = 0;
	minMagentaS = 0;


	//minami_whiteblance
	whitebalance_red	= 100;
	whitebalance_green	= 100;
	whitebalance_blue	= 800;

	update_params();
}

// --------------------------------------------------------------------------
// Thresholds::~Thresholds()
// デストラクタです。Thresholdsクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Thresholds::~Thresholds(){

}

void Thresholds::finalize()
{
	int changed = 0;

	// 閾値が変更されたかをチェック
	if (maxRedY != pConfig->getInt("THRESHOLD", "MAX_RED_Y"))    changed = 1;
	if (minRedY != pConfig->getInt("THRESHOLD", "MIN_RED_Y"))    changed = 1;
	if (maxRedU != pConfig->getInt("THRESHOLD", "MAX_RED_U"))    changed = 1;
	if (minRedU != pConfig->getInt("THRESHOLD", "MIN_RED_U"))    changed = 1;
	if (maxRedV != pConfig->getInt("THRESHOLD", "MAX_RED_V"))    changed = 1;
	if (minRedV != pConfig->getInt("THRESHOLD", "MIN_RED_V"))    changed = 1;
	if (maxRedH != pConfig->getInt("THRESHOLD", "MAX_RED_H"))    changed = 1;
	if (minRedH != pConfig->getInt("THRESHOLD", "MIN_RED_H"))    changed = 1;
	if (maxRedL != pConfig->getInt("THRESHOLD", "MAX_RED_L"))    changed = 1;
	if (minRedL != pConfig->getInt("THRESHOLD", "MIN_RED_L"))    changed = 1;
	if (maxRedS != pConfig->getInt("THRESHOLD", "MAX_RED_S"))    changed = 1;
	if (minRedS != pConfig->getInt("THRESHOLD", "MIN_RED_S"))    changed = 1;
	if (maxYellowY != pConfig->getInt("THRESHOLD", "MAX_YELLOW_Y")) changed = 1;
	if (minYellowY != pConfig->getInt("THRESHOLD", "MIN_YELLOW_Y")) changed = 1;
	if (maxYellowU != pConfig->getInt("THRESHOLD", "MAX_YELLOW_U")) changed = 1;
	if (minYellowU != pConfig->getInt("THRESHOLD", "MIN_YELLOW_U")) changed = 1;
	if (maxYellowV != pConfig->getInt("THRESHOLD", "MAX_YELLOW_V")) changed = 1;
	if (minYellowV != pConfig->getInt("THRESHOLD", "MIN_YELLOW_V")) changed = 1;
	if (maxYellowH != pConfig->getInt("THRESHOLD", "MAX_YELLOW_H")) changed = 1;
	if (minYellowH != pConfig->getInt("THRESHOLD", "MIN_YELLOW_H")) changed = 1;
	if (maxYellowL != pConfig->getInt("THRESHOLD", "MAX_YELLOW_L")) changed = 1;
	if (minYellowL != pConfig->getInt("THRESHOLD", "MIN_YELLOW_L")) changed = 1;
	if (maxYellowS != pConfig->getInt("THRESHOLD", "MAX_YELLOW_S")) changed = 1;
	if (minYellowS != pConfig->getInt("THRESHOLD", "MIN_YELLOW_S")) changed = 1;
	if (maxBlueY != pConfig->getInt("THRESHOLD", "MAX_BLUE_Y"))   changed = 1;
	if (minBlueY != pConfig->getInt("THRESHOLD", "MIN_BLUE_Y"))   changed = 1;
	if (maxBlueU != pConfig->getInt("THRESHOLD", "MAX_BLUE_U"))   changed = 1;
	if (minBlueU != pConfig->getInt("THRESHOLD", "MIN_BLUE_U"))   changed = 1;
	if (maxBlueV != pConfig->getInt("THRESHOLD", "MAX_BLUE_V"))   changed = 1;
	if (minBlueV != pConfig->getInt("THRESHOLD", "MIN_BLUE_V"))   changed = 1;
	if (maxBlueH != pConfig->getInt("THRESHOLD", "MAX_BLUE_H"))   changed = 1;
	if (minBlueH != pConfig->getInt("THRESHOLD", "MIN_BLUE_H"))   changed = 1;
	if (maxBlueL != pConfig->getInt("THRESHOLD", "MAX_BLUE_L"))   changed = 1;
	if (minBlueL != pConfig->getInt("THRESHOLD", "MIN_BLUE_L"))   changed = 1;
	if (maxBlueS != pConfig->getInt("THRESHOLD", "MAX_BLUE_S"))   changed = 1;
	if (minBlueS != pConfig->getInt("THRESHOLD", "MIN_BLUE_S"))   changed = 1;
	if (maxGreenY != pConfig->getInt("THRESHOLD", "MAX_GREEN_Y"))  changed = 1;
	if (minGreenY != pConfig->getInt("THRESHOLD", "MIN_GREEN_Y"))  changed = 1;
	if (maxGreenU != pConfig->getInt("THRESHOLD", "MAX_GREEN_U"))  changed = 1;
	if (minGreenU != pConfig->getInt("THRESHOLD", "MIN_GREEN_U"))  changed = 1;
	if (maxGreenV != pConfig->getInt("THRESHOLD", "MAX_GREEN_V"))  changed = 1;
	if (minGreenV != pConfig->getInt("THRESHOLD", "MIN_GREEN_V"))  changed = 1;
	if (maxGreenH != pConfig->getInt("THRESHOLD", "MAX_GREEN_H"))  changed = 1;
	if (minGreenH != pConfig->getInt("THRESHOLD", "MIN_GREEN_H"))  changed = 1;
	if (maxGreenL != pConfig->getInt("THRESHOLD", "MAX_GREEN_L"))  changed = 1;
	if (minGreenL != pConfig->getInt("THRESHOLD", "MIN_GREEN_L"))  changed = 1;
	if (maxGreenS != pConfig->getInt("THRESHOLD", "MAX_GREEN_S"))  changed = 1;
	if (minGreenS != pConfig->getInt("THRESHOLD", "MIN_GREEN_S"))  changed = 1;
	if (maxWhiteY != pConfig->getInt("THRESHOLD", "MAX_WHITE_Y"))  changed = 1;
	if (minWhiteY != pConfig->getInt("THRESHOLD", "MIN_WHITE_Y"))  changed = 1;
	if (maxWhiteU != pConfig->getInt("THRESHOLD", "MAX_WHITE_U"))  changed = 1;
	if (minWhiteU != pConfig->getInt("THRESHOLD", "MIN_WHITE_U"))  changed = 1;
	if (maxWhiteV != pConfig->getInt("THRESHOLD", "MAX_WHITE_V"))  changed = 1;
	if (minWhiteV != pConfig->getInt("THRESHOLD", "MIN_WHITE_V"))  changed = 1;
	if (maxWhiteH != pConfig->getInt("THRESHOLD", "MAX_WHITE_H"))  changed = 1;
	if (minWhiteH != pConfig->getInt("THRESHOLD", "MIN_WHITE_H"))  changed = 1;
	if (maxWhiteL != pConfig->getInt("THRESHOLD", "MAX_WHITE_L"))  changed = 1;
	if (minWhiteL != pConfig->getInt("THRESHOLD", "MIN_WHITE_L"))  changed = 1;
	if (maxWhiteS != pConfig->getInt("THRESHOLD", "MAX_WHITE_S"))  changed = 1;
	if (minWhiteS != pConfig->getInt("THRESHOLD", "MIN_WHITE_S"))  changed = 1;
	if (maxBlackY != pConfig->getInt("THRESHOLD", "MAX_BLACK_Y"))  changed = 1;
	if (minBlackY != pConfig->getInt("THRESHOLD", "MIN_BLACK_Y"))  changed = 1;
	if (maxBlackU != pConfig->getInt("THRESHOLD", "MAX_BLACK_U"))  changed = 1;
	if (minBlackU != pConfig->getInt("THRESHOLD", "MIN_BLACK_U"))  changed = 1;
	if (maxBlackV != pConfig->getInt("THRESHOLD", "MAX_BLACK_V"))  changed = 1;
	if (minBlackV != pConfig->getInt("THRESHOLD", "MIN_BLACK_V"))  changed = 1;
	if (maxBlackH != pConfig->getInt("THRESHOLD", "MAX_BLACK_H"))  changed = 1;
	if (minBlackH != pConfig->getInt("THRESHOLD", "MIN_BLACK_H"))  changed = 1;
	if (maxBlackL != pConfig->getInt("THRESHOLD", "MAX_BLACK_L"))  changed = 1;
	if (minBlackL != pConfig->getInt("THRESHOLD", "MIN_BLACK_L"))  changed = 1;
	if (maxBlackS != pConfig->getInt("THRESHOLD", "MAX_BLACK_S"))  changed = 1;
	if (minBlackS != pConfig->getInt("THRESHOLD", "MIN_BLACK_S"))  changed = 1;

	//マゼンタ_minamizaki20170608
	if (maxMagentaY != pConfig->getInt("THRESHOLD", "MAX_MAGENTA_Y"))  changed = 1;
	if (minMagentaY != pConfig->getInt("THRESHOLD", "MIN_MAGENTA_Y"))  changed = 1;
	if (maxMagentaU != pConfig->getInt("THRESHOLD", "MAX_MAGENTA_U"))  changed = 1;
	if (minMagentaU != pConfig->getInt("THRESHOLD", "MIN_MAGENTA_U"))  changed = 1;
	if (maxMagentaV != pConfig->getInt("THRESHOLD", "MAX_MAGENTA_V"))  changed = 1;
	if (minMagentaV != pConfig->getInt("THRESHOLD", "MIN_MAGENTA_V"))  changed = 1;
	if (maxMagentaH != pConfig->getInt("THRESHOLD", "MAX_MAGENTA_H"))  changed = 1;
	if (minMagentaH != pConfig->getInt("THRESHOLD", "MIN_MAGENTA_H"))  changed = 1;
	if (maxMagentaL != pConfig->getInt("THRESHOLD", "MAX_MAGENTA_L"))  changed = 1;
	if (minMagentaL != pConfig->getInt("THRESHOLD", "MIN_MAGENTA_L"))  changed = 1;
	if (maxMagentaS != pConfig->getInt("THRESHOLD", "MAX_MAGENTA_S"))  changed = 1;
	if (minMagentaS != pConfig->getInt("THRESHOLD", "MIN_MAGENTA_S"))  changed = 1;

	//サイアン_minamizaki20170712
	if (maxCyanY != pConfig->getInt("THRESHOLD", "MAX_CYAN_Y"))  changed = 1;
	if (minCyanY != pConfig->getInt("THRESHOLD", "MIN_CYAN_Y"))  changed = 1;
	if (maxCyanU != pConfig->getInt("THRESHOLD", "MAX_CYAN_U"))  changed = 1;
	if (minCyanU != pConfig->getInt("THRESHOLD", "MIN_CYAN_U"))  changed = 1;
	if (maxCyanV != pConfig->getInt("THRESHOLD", "MAX_CYAN_V"))  changed = 1;
	if (minCyanV != pConfig->getInt("THRESHOLD", "MIN_CYAN_V"))  changed = 1;
	if (maxCyanH != pConfig->getInt("THRESHOLD", "MAX_CYAN_H"))  changed = 1;
	if (minCyanH != pConfig->getInt("THRESHOLD", "MIN_CYAN_H"))  changed = 1;
	if (maxCyanL != pConfig->getInt("THRESHOLD", "MAX_CYAN_L"))  changed = 1;
	if (minCyanL != pConfig->getInt("THRESHOLD", "MIN_CYAN_L"))  changed = 1;
	if (maxCyanS != pConfig->getInt("THRESHOLD", "MAX_CYAN_S"))  changed = 1;
	if (minCyanS != pConfig->getInt("THRESHOLD", "MIN_CYAN_S"))  changed = 1;

	//minami20170720_whiteblance
	if (whitebalance_red != pConfig->getInt("THRESHOLD", "WB_RED")) changed = 1;
	if (whitebalance_green != pConfig->getInt("THRESHOLD", "WB_GREEN")) changed = 1;
	if (whitebalance_blue != pConfig->getInt("THRESHOLD", "WB_BLUE")) changed = 1;

	// 閾値が変更された？
	if (changed) {
		if (MessageBox(NULL, "画像認識のパラメータが変更されています\n変更を保存しますか？", "保存確認", MB_YESNO | MB_ICONWARNING | MB_TOPMOST) == IDYES) {
			// 閾値を保存
			update_params(true);
		}
	}
}
void Thresholds::update_params(bool overwrite){

	maxRedY = pConfig->find_or_init("THRESHOLD", "MAX_RED_Y", maxRedY, "", overwrite);
	minRedY = pConfig->find_or_init("THRESHOLD", "MIN_RED_Y", minRedY, "", overwrite);
	maxRedU = pConfig->find_or_init("THRESHOLD", "MAX_RED_U", maxRedU, "", overwrite);
	minRedU = pConfig->find_or_init("THRESHOLD", "MIN_RED_U", minRedU, "", overwrite);
	maxRedV = pConfig->find_or_init("THRESHOLD", "MAX_RED_V", maxRedV, "", overwrite);
	minRedV = pConfig->find_or_init("THRESHOLD", "MIN_RED_V", minRedV, "", overwrite);
	maxRedH = pConfig->find_or_init("THRESHOLD", "MAX_RED_H", maxRedH, "", overwrite);
	minRedH = pConfig->find_or_init("THRESHOLD", "MIN_RED_H", minRedH, "", overwrite);
	maxRedL = pConfig->find_or_init("THRESHOLD", "MAX_RED_L", maxRedL, "", overwrite);
	minRedL = pConfig->find_or_init("THRESHOLD", "MIN_RED_L", minRedL, "", overwrite);
	maxRedS = pConfig->find_or_init("THRESHOLD", "MAX_RED_S", maxRedS, "", overwrite);
	minRedS = pConfig->find_or_init("THRESHOLD", "MIN_RED_S", minRedS, "", overwrite);
	maxYellowY = pConfig->find_or_init("THRESHOLD", "MAX_YELLOW_Y", maxYellowY, "", overwrite);
	minYellowY = pConfig->find_or_init("THRESHOLD", "MIN_YELLOW_Y", minYellowY, "", overwrite);
	maxYellowU = pConfig->find_or_init("THRESHOLD", "MAX_YELLOW_U", maxYellowU, "", overwrite);
	minYellowU = pConfig->find_or_init("THRESHOLD", "MIN_YELLOW_U", minYellowU, "", overwrite);
	maxYellowV = pConfig->find_or_init("THRESHOLD", "MAX_YELLOW_V", maxYellowV, "", overwrite);
	minYellowV = pConfig->find_or_init("THRESHOLD", "MIN_YELLOW_V", minYellowV, "", overwrite);
	maxYellowH = pConfig->find_or_init("THRESHOLD", "MAX_YELLOW_H", maxYellowH, "", overwrite);
	minYellowH = pConfig->find_or_init("THRESHOLD", "MIN_YELLOW_H", minYellowH, "", overwrite);
	maxYellowL = pConfig->find_or_init("THRESHOLD", "MAX_YELLOW_L", maxYellowL, "", overwrite);
	minYellowL = pConfig->find_or_init("THRESHOLD", "MIN_YELLOW_L", minYellowL, "", overwrite);
	maxYellowS = pConfig->find_or_init("THRESHOLD", "MAX_YELLOW_S", maxYellowS, "", overwrite);
	minYellowS = pConfig->find_or_init("THRESHOLD", "MIN_YELLOW_S", minYellowS, "", overwrite);
	maxBlueY = pConfig->find_or_init("THRESHOLD", "MAX_BLUE_Y", maxBlueY, "", overwrite);
	minBlueY = pConfig->find_or_init("THRESHOLD", "MIN_BLUE_Y", minBlueY, "", overwrite);
	maxBlueU = pConfig->find_or_init("THRESHOLD", "MAX_BLUE_U", maxBlueU, "", overwrite);
	minBlueU = pConfig->find_or_init("THRESHOLD", "MIN_BLUE_U", minBlueU, "", overwrite);
	maxBlueV = pConfig->find_or_init("THRESHOLD", "MAX_BLUE_V", maxBlueV, "", overwrite);
	minBlueV = pConfig->find_or_init("THRESHOLD", "MIN_BLUE_V", minBlueV, "", overwrite);
	maxBlueH = pConfig->find_or_init("THRESHOLD", "MAX_BLUE_H", maxBlueH, "", overwrite);
	minBlueH = pConfig->find_or_init("THRESHOLD", "MIN_BLUE_H", minBlueH, "", overwrite);
	maxBlueL = pConfig->find_or_init("THRESHOLD", "MAX_BLUE_L", maxBlueL, "", overwrite);
	minBlueL = pConfig->find_or_init("THRESHOLD", "MIN_BLUE_L", minBlueL, "", overwrite);
	maxBlueS = pConfig->find_or_init("THRESHOLD", "MAX_BLUE_S", maxBlueS, "", overwrite);
	minBlueS = pConfig->find_or_init("THRESHOLD", "MIN_BLUE_S", minBlueS, "", overwrite);
	maxGreenY = pConfig->find_or_init("THRESHOLD", "MAX_GREEN_Y", maxGreenY, "", overwrite);
	minGreenY = pConfig->find_or_init("THRESHOLD", "MIN_GREEN_Y", minGreenY, "", overwrite);
	maxGreenU = pConfig->find_or_init("THRESHOLD", "MAX_GREEN_U", maxGreenU, "", overwrite);
	minGreenU = pConfig->find_or_init("THRESHOLD", "MIN_GREEN_U", minGreenU, "", overwrite);
	maxGreenV = pConfig->find_or_init("THRESHOLD", "MAX_GREEN_V", maxGreenV, "", overwrite);
	minGreenV = pConfig->find_or_init("THRESHOLD", "MIN_GREEN_V", minGreenV, "", overwrite);
	maxGreenH = pConfig->find_or_init("THRESHOLD", "MAX_GREEN_H", maxGreenH, "", overwrite);
	minGreenH = pConfig->find_or_init("THRESHOLD", "MIN_GREEN_H", minGreenH, "", overwrite);
	maxGreenL = pConfig->find_or_init("THRESHOLD", "MAX_GREEN_L", maxGreenL, "", overwrite);
	minGreenL = pConfig->find_or_init("THRESHOLD", "MIN_GREEN_L", minGreenL, "", overwrite);
	maxGreenS = pConfig->find_or_init("THRESHOLD", "MAX_GREEN_S", maxGreenS, "", overwrite);
	minGreenS = pConfig->find_or_init("THRESHOLD", "MIN_GREEN_S", minGreenS, "", overwrite);
	maxWhiteY = pConfig->find_or_init("THRESHOLD", "MAX_WHITE_Y", maxWhiteY, "", overwrite);
	minWhiteY = pConfig->find_or_init("THRESHOLD", "MIN_WHITE_Y", minWhiteY, "", overwrite);
	maxWhiteU = pConfig->find_or_init("THRESHOLD", "MAX_WHITE_U", maxWhiteU, "", overwrite);
	minWhiteU = pConfig->find_or_init("THRESHOLD", "MIN_WHITE_U", minWhiteU, "", overwrite);
	maxWhiteV = pConfig->find_or_init("THRESHOLD", "MAX_WHITE_V", maxWhiteV, "", overwrite);
	minWhiteV = pConfig->find_or_init("THRESHOLD", "MIN_WHITE_V", minWhiteV, "", overwrite);
	maxWhiteH = pConfig->find_or_init("THRESHOLD", "MAX_WHITE_H", maxWhiteH, "", overwrite);
	minWhiteH = pConfig->find_or_init("THRESHOLD", "MIN_WHITE_H", minWhiteH, "", overwrite);
	maxWhiteL = pConfig->find_or_init("THRESHOLD", "MAX_WHITE_L", maxWhiteL, "", overwrite);
	minWhiteL = pConfig->find_or_init("THRESHOLD", "MIN_WHITE_L", minWhiteL, "", overwrite);
	maxWhiteS = pConfig->find_or_init("THRESHOLD", "MAX_WHITE_S", maxWhiteS, "", overwrite);
	minWhiteS = pConfig->find_or_init("THRESHOLD", "MIN_WHITE_S", minWhiteS, "", overwrite);
	maxBlackY = pConfig->find_or_init("THRESHOLD", "MAX_BLACK_Y", maxBlackY, "", overwrite);
	minBlackY = pConfig->find_or_init("THRESHOLD", "MIN_BLACK_Y", minBlackY, "", overwrite);
	maxBlackU = pConfig->find_or_init("THRESHOLD", "MAX_BLACK_U", maxBlackU, "", overwrite);
	minBlackU = pConfig->find_or_init("THRESHOLD", "MIN_BLACK_U", minBlackU, "", overwrite);
	maxBlackV = pConfig->find_or_init("THRESHOLD", "MAX_BLACK_V", maxBlackV, "", overwrite);
	minBlackV = pConfig->find_or_init("THRESHOLD", "MIN_BLACK_V", minBlackV, "", overwrite);
	maxBlackH = pConfig->find_or_init("THRESHOLD", "MAX_BLACK_H", maxBlackH, "", overwrite);
	minBlackH = pConfig->find_or_init("THRESHOLD", "MIN_BLACK_H", minBlackH, "", overwrite);
	maxBlackL = pConfig->find_or_init("THRESHOLD", "MAX_BLACK_L", maxBlackL, "", overwrite);
	minBlackL = pConfig->find_or_init("THRESHOLD", "MIN_BLACK_L", minBlackL, "", overwrite);
	maxBlackS = pConfig->find_or_init("THRESHOLD", "MAX_BLACK_S", maxBlackS, "", overwrite);
	minBlackS = pConfig->find_or_init("THRESHOLD", "MIN_BLACK_S", minBlackS, "", overwrite);
	maxMagentaY = pConfig->find_or_init("THRESHOLD", "MAX_MAGENTA_Y", maxMagentaY, "", overwrite);
	minMagentaY = pConfig->find_or_init("THRESHOLD", "MIN_MAGENTA_Y", minMagentaY, "", overwrite);
	maxMagentaU = pConfig->find_or_init("THRESHOLD", "MAX_MAGENTA_U", maxMagentaU, "", overwrite);
	minMagentaU = pConfig->find_or_init("THRESHOLD", "MIN_MAGENTA_U", minMagentaU, "", overwrite);
	maxMagentaV = pConfig->find_or_init("THRESHOLD", "MAX_MAGENTA_V", maxMagentaV, "", overwrite);
	minMagentaV = pConfig->find_or_init("THRESHOLD", "MIN_MAGENTA_V", minMagentaV, "", overwrite);
	maxMagentaH = pConfig->find_or_init("THRESHOLD", "MAX_MAGENTA_H", maxMagentaH, "", overwrite);
	minMagentaH = pConfig->find_or_init("THRESHOLD", "MIN_MAGENTA_H", minMagentaH, "", overwrite);
	maxMagentaL = pConfig->find_or_init("THRESHOLD", "MAX_MAGENTA_L", maxMagentaL, "", overwrite);
	minMagentaL = pConfig->find_or_init("THRESHOLD", "MIN_MAGENTA_L", minMagentaL, "", overwrite);
	maxMagentaS = pConfig->find_or_init("THRESHOLD", "MAX_MAGENTA_S", maxMagentaS, "", overwrite);
	minMagentaS = pConfig->find_or_init("THRESHOLD", "MIN_MAGENTA_S", minMagentaS, "", overwrite);
	maxCyanY = pConfig->find_or_init("THRESHOLD", "MAX_CYAN_Y", maxCyanY, "", overwrite);
	minCyanY = pConfig->find_or_init("THRESHOLD", "MIN_CYAN_Y", minCyanY, "", overwrite);
	maxCyanU = pConfig->find_or_init("THRESHOLD", "MAX_CYAN_U", maxCyanU, "", overwrite);
	minCyanU = pConfig->find_or_init("THRESHOLD", "MIN_CYAN_U", minCyanU, "", overwrite);
	maxCyanV = pConfig->find_or_init("THRESHOLD", "MAX_CYAN_V", maxCyanV, "", overwrite);
	minCyanV = pConfig->find_or_init("THRESHOLD", "MIN_CYAN_V", minCyanV, "", overwrite);
	maxCyanH = pConfig->find_or_init("THRESHOLD", "MAX_CYAN_H", maxCyanH, "", overwrite);
	minCyanH = pConfig->find_or_init("THRESHOLD", "MIN_CYAN_H", minCyanH, "", overwrite);
	maxCyanL = pConfig->find_or_init("THRESHOLD", "MAX_CYAN_L", maxCyanL, "", overwrite);
	minCyanL = pConfig->find_or_init("THRESHOLD", "MIN_CYAN_L", minCyanL, "", overwrite);
	maxCyanS = pConfig->find_or_init("THRESHOLD", "MAX_CYAN_S", maxCyanS, "", overwrite);
	minCyanS = pConfig->find_or_init("THRESHOLD", "MIN_CYAN_S", minCyanS, "", overwrite);
	whitebalance_red = pConfig->find_or_init("THRESHOLD", "WB_RED", whitebalance_red, "", overwrite);
	whitebalance_green = pConfig->find_or_init("THRESHOLD", "WB_GREEN", whitebalance_green, "", overwrite);
	whitebalance_blue = pConfig->find_or_init("THRESHOLD", "WB_BLUE", whitebalance_blue, "", overwrite);

}