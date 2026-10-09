#ifndef __HEADER_CAMERA__
#define __HEADER_CAMERA__

#include "../../parameter.h"
#include "../../musashi_player_base.hpp"
#include "opencv2/opencv.hpp"
#include <musashi.h>
#include <bgapi.hpp>

// 画像サイズ
#if CAMERA_SIZE
const int CAMERA_WIDTH = 656;   // 幅
const int CAMERA_HEIGHT = 490;   // 高さ
#else
const int CAMERA_WIDTH = 328;   // 幅
const int CAMERA_HEIGHT = 245;   // 高さ
#endif

// キャプチャサイズ
#define CAMERA_320x240      0
#define CAMERA_640x480      1

// フォーマット
#define CAMERA_YUV422       0
#define CAMERA_YUV411       1
#define CAMERA_RGB          2

// フレームレート
#define CAMERA_15FPS        3
#define CAMERA_30FPS        4
#define CAMERA_60FPS        5

// ホワイトバランス最大最小値
#define MAX_WB              8
#define MIN_WB              1

// オフセット
struct CAMERA_OFFSET {
	int x;
	int y;
	int angle;
};

// Cameraクラス
class Camera : MusashiPlayerBase {
public:
	// コンストラクタとデストラクタ
	Camera(Config::Manager *pConfig);
	~Camera();

	// 初期化・終了
	int  initialize(int size = CAMERA_SIZE);
	void finalize(void);
	void update_params(bool overwrite = false);

	// 画像の取得
	IplImage* getImage(int width, int height);
	IplImage* getImageDebug(int width, int height);	//デバグ用(Baumerを使用しない)

	void setWhiteBalance(float red, float green, float blue);

	// オフセット
	CAMERA_OFFSET offset;

private:
	// 新カメラ
	BGAPI::System * pBGSystem;
	BGAPI::Camera * pBGCamera;
	BGAPI::Image * pBGImage;
	BGAPI_FeatureState state;	// variable for Device Information
	BGAPIX_SystemInfo sysdeviceinfo;
	BGAPIX_CameraInfo camdeviceinfo;
	BGAPIX_CameraImageFormat cformat; // variable for Parametrization of the Camera
	BGAPIX_TypeListINT formatlist; // 4.3 variable for Parametrization
	BGAPIX_CameraPixelFormat pformat; // 4.3.2 variable for Pixelformat
	BGAPIX_TypeListINT pixellist; // 4.3.2 variable for Pixelformat
	BGAPIX_TypeRangeINT rangedint; // 4.3.3 variable for exposure
	BGAPIX_TypeRangeINT packetsize;// variable for packet size

	// 設定値
	int gain, min_gain, max_gain;   // ゲイン
	float red, green, blue;			// ホワイトバランス（configで1～8までの実数に設定)
	std::string ip;	//ip
	std::string subnet;	//subnet
	std::string gateway;	//gateway

	IplImage *debugImage;
};

#endif