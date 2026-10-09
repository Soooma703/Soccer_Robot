#include "./vision.h"


// --------------------------------------------------------------------------
// Vision::Vision()
// コンストラクタです。Visionクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Vision::Vision(Config::Manager* pConfig) : MusashiPlayerBase(pConfig)
{
	this->pConfig = pConfig;
	thresholds = new Thresholds(this->pConfig);

	filename_geometory = pConfig->find_or_init("VISION", "GEOMETRY", "geom.pol", "");
	filename_ball_geometory = pConfig->find_or_init("VISION", "BALL_GEOMETRY", "ballgeom.pol", "");
	filename_datamap = pConfig->find_or_init("VISION", "DATAMAP", "datamap.bin", "");
	filename_fieldmap = pConfig->find_or_init("VISION", "FIELDMAP", "fieldmap.bmp", "");
	filename_likelihoodmap = pConfig->find_or_init("VISION", "LIKELIHOODMAP", "likelihoodmap.bmp", "");
	filename_errmap = pConfig->find_or_init("VISION", "ERRMAP", "errmap.bmp", "");
	filename_mask = pConfig->find_or_init("VISION", "MASK", "mask.bmp", "");

	// データマップ
	//for (int i = 0; i < TOTAL_LINE_NUM; i++) {
	//    if (!(dataMap[i] = cvCreateImage(cvSize(IMAGE_WIDTH, IMAGE_HEIGHT), IPL_DEPTH_32F, 1))) {
	//        muError("メモリの確保に失敗しました");
	//        exit(-1);
	//    }
	//}

#if OUTPUT_VIDEO
	// ビデオ書き出し用
	char filename[256];
	cv::VideoWriter writer;
	SYSTEMTIME st;
	GetLocalTime(&st);
	sprintf(filename, "cam%d%02d%02d%02d%02d%02d.avi", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
	vcam = cvCreateVideoWriter(filename, CV_FOURCC('D', 'I', 'B', ' '), 15, cv::Size(IMAGE_WIDTH, IMAGE_HEIGHT));


#endif
}

// --------------------------------------------------------------------------
// Vision::~Vision()
// デストラクタです。Visionクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Vision::~Vision()
{
	delete(thresholds);

	// メモリ解放
	//for (int i = 0; i < TOTAL_LINE_NUM; i++) cvReleaseImage(&dataMap[i]);

#if OUTPUT_VIDEO
	// ビデオ書き出し
	cvReleaseVideoWriter(&vcam);
	//writer.release();
#endif
}

// --------------------------------------------------------------------------
// Vision::initialize(データ)
// Visionの初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::initialize(Data& data, Camera* pCamera)
{
	// カメラへのアクセス用ポインタを登録
	this->pCamera = pCamera;

	std::string tmp;

	// ジオメトリデータ読み込み
	tmp = DIR_CONFIG + filename_geometory;
	if (!loadGeometry(tmp.c_str())) {
		muError("ジオメトリデータの読み込みに失敗しました");
		return 0;
	}

	tmp = DIR_CONFIG + filename_ball_geometory;
	if (!loadBallGeometry(tmp.c_str())) {
		muError("ボール用ジオメトリデータの読み込みに失敗しました");
		return 0;
	}

	// フィールドマップ読み込み
	tmp = DIR_CONFIG + filename_fieldmap;
	if (!loadFieldMap(tmp.c_str())) {
		muError("フィールドマップの読み込みに失敗しました");
		return 0;
	}

	// 尤度マップ読み込み
	tmp = DIR_CONFIG + filename_likelihoodmap;
	if (!loadLikelihoodMap(tmp.c_str())) {
		muError("尤度場マップの読み込みに失敗しました");
		return 0;
	}

	// エラーマップ読み込み
	tmp = DIR_CONFIG + filename_errmap;
	if (!loadErrMap(tmp.c_str())) {
		muError("エラーマップの読み込みに失敗しました");
		return 0;
	}

	// データマップ読み込み
	//tmp = DIR_CONFIG + filename_datamap;
	//if (!loadDataMap(tmp.c_str())) {
	//    muError("データマップの読み込みに失敗しました");
	//    return 0;
	//}

	// マスク読み込み
	tmp = DIR_CONFIG + filename_mask;
	if (!loadMask(tmp.c_str())) {
		muError("マスク画像の読み込みに失敗しました");
		return 0;
	}

	// インターフェース生成
	if (data.debug) {
		if (!createUI(data)) {
			muError("インターフェースの生成に失敗しました");
			return 0;
		}
	}

	return 1;
}

// --------------------------------------------------------------------------
// Vision::main(データ)
// メイン処理
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Vision::main(Data& data)
{

	// ウィンドウ切り替え
	static int debug = data.debug;
	if (muKeyPush('W')) data.debug = (!data.debug) ? 1 : 0;

	//画像に合わせてサーボon off
	//if(data.hardware.servo_switch == 1) data.debug = 1;
	//else if(data.hardware.servo_switch == 0) data.debug = 0;

	//   if (debug != data.debug) {
	//	if (data.debug){
	//		createUI(data);
	//		data.hardware.motors.enable = 0;
	//	}
	//	else{
	//		destroyUI();
	//		data.hardware.motors.enable = 1;
	//	}
	//   }
	//   debug = data.debug;

	if (debug != data.debug) {
		if (data.debug) {
			createUI(data);
		}
		else {
			destroyUI();
		}
	}

	debug = data.debug;

	// カメラ画像取得
	images.camera = pCamera->getImage(IMAGE_WIDTH, IMAGE_HEIGHT);

	if (images.camera != NULL) {

#if OUTPUT_VIDEO
		// ビデオ書き出し
		CvRect roi = cvGetImageROI(images.camera);
		IplImage* displayFrame = cvCreateImage(cvSize(roi.width, roi.height), images.camera->depth, images.camera->nChannels);
		cvCopy(images.camera, displayFrame, NULL);

		IplImage* videoFrame = displayFrame;
		if (displayFrame->width != IMAGE_WIDTH || displayFrame->height != IMAGE_HEIGHT) {
			videoFrame = cvCreateImage(cvSize(IMAGE_WIDTH, IMAGE_HEIGHT), displayFrame->depth, displayFrame->nChannels);
			cvResize(displayFrame, videoFrame, CV_INTER_LINEAR);
		}

		cvWriteFrame(vcam, videoFrame);

		if (videoFrame != displayFrame) cvReleaseImage(&videoFrame);
		cvReleaseImage(&displayFrame);



#endif

		// RGB抽出
		cvSplit(images.camera, images.R, images.G, images.B, NULL);

		// RGB->YUV色変換
		cvCvtColor(images.camera, images.YUV, CV_BGR2YUV);

		// YUV抽出
		cvSplit(images.YUV, images.Y, images.U, images.V, NULL);

		// RGB->HSV色変換
		cvCvtColor(images.camera, images.HLS, CV_BGR2HLS_FULL);


		// HSV抽出
		cvSplit(images.HLS, images.H, images.L, images.S, NULL);

		// 環境光除去
		//Retinex();

		// エッジ検出 -> なんでここで??
		//cvCanny(images.Y, images.edges, 30, 200);

		// 自己位置用
		cvCvtColor(images.map, images.position, CV_GRAY2RGB);

		// ホワイトバランス自動設定
		// autoWhiteBalance();
		// 明るさ自動設定
		// autoIris();
		pCamera->setWhiteBalance((float)thresholds->whitebalance_red * 0.01f, (float)thresholds->whitebalance_green * 0.01f, (float)thresholds->whitebalance_blue * 0.01f);

		// 凹凸係数による輝度補正 hanaoka20260415
		bumpy(3);

		// 色抽出
		if (data.ball_color == RED)    extractRed();

		if (data.ball_color == YELLOW) extractYellow();

		extractGreen();
		extractWhite();
		extractBlack();
		if (data.color == MAGENTA) extractMagenta();

		if (data.color == CYAN) extractCyan();

		// フィールド検出
		detectField(data);

		// 白線検出
		detectLines(data);

		// 自己位置推定
		selfLocalization(data);

		// ボール2値化と検出
		if (data.action == Action::CalibBall) calibBall(data);
		else detectBall(data);

		// 障害物検出
		detectObstacles(data);

		//minami20170608
		detectBeta_for_pass(data);

		// デバッグ用
		if (data.debug) {
			// カメラ画像が最前面にある
			if (GetForegroundWindow() == FindWindow(NULL, "Camera")) {
				// Shift+方向キーで位置調整
				if (muKeyDown(VK_SHIFT)) {
					if (muKeyDown(VK_UP))    pCamera->offset.y++;
					if (muKeyDown(VK_DOWN))  pCamera->offset.y--;
					if (muKeyDown(VK_LEFT))  pCamera->offset.x++;
					if (muKeyDown(VK_RIGHT)) pCamera->offset.x--;
				}

				// Ctrl+方向キーで角度調整
				if (muKeyDown(VK_CONTROL)) {
					if (muKeyDown(VK_LEFT))  pCamera->offset.angle++;
					if (muKeyDown(VK_RIGHT)) pCamera->offset.angle--;
					if (muKeyPush(VK_UP))    pCamera->offset.angle += 90;
					if (muKeyPush(VK_DOWN))  pCamera->offset.angle -= 90;
					if (pCamera->offset.angle > 360) pCamera->offset.angle = 0;
					if (pCamera->offset.angle < 0) pCamera->offset.angle = 360;
				}
			}

#if USE_COMPASS
			// 方位センサの向き
			static int show = 1;
			if (muKeyPush('C')) show ^= 1;
			if (show) {
				CvPoint pt;
				pt.x = (int)(images.center.x + 45.0 * cos(data.hardware.compass - M_PI / 2.0));
				pt.y = (int)(images.center.y + 45.0 * sin(data.hardware.compass - M_PI / 2.0));
				cvLine(images.camera, images.center, pt, CV_RGB(255, 255, 0), 2);
				if (USE_GYRO) {
					CvPoint pt2;
					pt2.x = (int)(images.center.x + 45.0 * cos(data.hardware.gyro - M_PI / 2.0));
					pt2.y = (int)(images.center.y + 45.0 * sin(data.hardware.gyro - M_PI / 2.0));
					cvLine(images.camera, images.center, pt2, CV_RGB(0, 255, 255), 2);
				}
			}
#endif

			// 距離校正中
			if (data.action == Action::CalibDistance) {
				std::string tmp;
				tmp = DIR_CONFIG + filename_geometory;
				calibGeometry(tmp.c_str());
			}
			else if (data.action == Action::CalibBallDistance) {
				std::string tmp;
				tmp = DIR_CONFIG + filename_ball_geometory;
				calibBallGeometry(tmp.c_str());
			}

			// カメラ画像の中心に○を描く
			const int radius = (int)(MIN(IMAGE_HALF_WIDTH, IMAGE_HALF_HEIGHT) * 0.25);
			cvCircle(images.camera, images.center, radius, CV_RGB(0, 255, 255));

			// 移動目標描画
			CvPoint pos;
			pos = cvPoint((int)(120 - data.moveto_position.y * METER_TO_PIXEL), (int)(120 - data.moveto_position.x * METER_TO_PIXEL));
			cvCircle(images.position, pos, 3, CV_RGB(0, 200, 200), 2);

			// インターフェース表示
			showUI(data);
		}

		cvReleaseImage(&images.camera);
	}

	return 1;
}

// --------------------------------------------------------------------------
// Vision::finalize(引数なし)
// Visionの終了
// 戻り値 なし    
// --------------------------------------------------------------------------
void Vision::finalize(void)
{
	// インターフェース破棄
	destroyUI();

	thresholds->finalize();
}