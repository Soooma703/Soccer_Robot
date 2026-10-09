#ifndef __HEADER_VISION__
#define __HEADER_VISION__

#include <musashi.h>
#include "opencv2/opencv.hpp"
#include "../../../musashi_player_base.hpp"
#include "../hardware/camera/camera.h"
//#include "./condensation/condensation.h"
#include "./montecarlo/montecarlo.h"
#include "./images/images.h"
#include "./kalman/kalman.h"
#include "./thresholds/thresholds.h"
#include "./window/window.h"
#include "../data/data.h"
#include "../hardware/hardware.h"
//#include "o1_spatial_gaussian_filter.hpp"

// オプション
#define OUTPUT_VIDEO       1   // 動画出力             (0:OFF 1:ON)
#define PF_SERVO_LINK       1   // サーボ連動再分布     (0:OFF 1:ON)


// 白線・データマップ用
const int LAYER_NUM = 2;
const int LINE_NUM = 60;
//const int TOTAL_LINE_NUM = (LINE_NUM*((1<<LAYER_NUM)-1));
const int TOTAL_LINE_NUM = LINE_NUM * LAYER_NUM;

const double SIGMA = 1.0;

// 障害物ラベリング用
const int LABEL_NUM = 32;

// 障害物幅
const float OBS_WIDTH = 0.50;

// 障害物認識距離
const float OBS_RANGE = 10.0;// 3.0;

// フィールド外障害物認識範囲
const float OBS_OUTSIDE = (float)0.01;

// ピクセル/距離
const double coefficientMeterToPixel = 0.1; //0.1w

//const double METER_TO_PIXEL = (IMAGE_WIDTH*0.05);
const double METER_TO_PIXEL = (IMAGE_WIDTH * coefficientMeterToPixel);          //MOEKO変更20190814
const double PIXEL_TO_METER = (1.0 / METER_TO_PIXEL);

// Visionクラス
class Vision : MusashiPlayerBase {
public:
	// コンストラクタとデストラクタ
	Vision(Config::Manager *pConfig);
	~Vision();

	// 初期化
	int initialize(Data &data, Camera *pCamera);

	// メイン処理
	int main(Data &data);

	//
	void scanObstacles(Data &data, Obstacle &tmp, float minang, float maxang);

	// 終了
	void finalize(void);


private:
	// メンバ変数
	Config::Manager *pConfig;

	std::string filename_geometory;
	std::string filename_ball_geometory;
	std::string filename_datamap;
	std::string filename_fieldmap;
	std::string filename_likelihoodmap;
	std::string filename_errmap;
	std::string filename_mask;

	Images        images;
	Camera        *pCamera;
	Kalman3D      kalmanBall;
	Kalman        kalmanObstacles[LABEL_NUM];
	Polar         lines[TOTAL_LINE_NUM];
	Polar		  onlines[TOTAL_LINE_NUM];
	Polar		  obslines[MAX_OBSTACLE_NUM];
	IplImage     *dataMap[TOTAL_LINE_NUM];
	//ConDensation  condensation;
	MonteCarlo    montecarlo;
	Thresholds    *thresholds;

	Window wndCamera;
	Window wndPos;
	Window wndRed;
	Window wndYellow;
	Window wndGreen;
	Window wndWhite;
	Window wndBlack;

	//minami 20170608
	Window wndobs;
	Window wndpass;
	Window wndwhitebalance;

	// マスク画像
	int saveMask(const char *filename);
	int loadMask(const char *filename);

	// フィールド画像
	int saveFieldMap(const char *filename);
	int loadFieldMap(const char *filename);
	int loadLikelihoodMap(const char *filename);
	int loadErrMap(const char *filename);

	// video
	CvVideoWriter* vcam;

	// ジオメトリ
	int  loadGeometry(const char *filename);
	int  loadBallGeometry(const char *filename);
	int  saveGeometry(const char *filename, double *pixel, double *distance, int num);
	void calibGeometry(const char *filename);
	void calibBallGeometry(const char *filename);

	// データマップ
	int loadDataMap(const char *filename);
	int saveDataMap(const char *filename);

	// インターフェース
	int  createUI(Data &data);
	void showUI(Data &data);
	void spoit(Data &data);
	void destroyUI(void);

	// 自動調整
	void autoIris(void);
	void autoWhiteBalance(void);

	// 凹凸係数による輝度補正 hananoka20260415
	void bumpy(int kernel);

	// 色抽出
	void extractRed(void);
	void extractYellow(void);
	void extractBlue(void);
	void extractGreen(void);
	void extractWhite(void);
	void extractBlack(void);
	void extractMagenta(void);
	void extractCyan(void);
	// 環境光除去
	void Retinex(void);

	// フィールド
	void detectField(Data &data);

	// 白線
	void detectLines(Data &data);

	// ボール
	void detectBall(Data &data);

	// ボールキャリブレーション
	void calibBall(Data &data);

	// 障害物
	void detectObstacles(Data &data);

	//minamizaki201706
	void detectBeta_for_pass(Data &data);

	// 自己位置
	void selfLocalization(Data &data);
	double calcLikelihood(double x, double y, double angle);
	double AppErrFunc(double x, double y, double angle);
	int musign(double x);
};

#endif