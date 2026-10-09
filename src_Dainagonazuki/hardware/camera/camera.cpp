#include "./camera.h"
#include "../../hardware.h"

// --------------------------------------------------------------------------
// Camera::Camera()
// コンストラクタです。Cameraクラスを生成する際に呼び出されます。
// --------------------------------------------------------------------------
Camera::Camera(Config::Manager *pConfig) : MusashiPlayerBase(pConfig)
{
	// 初期値
	gain = 1.0f;
	offset.x = 5;
	offset.y = 0;
	offset.angle = 0;
	ip = "172.16.44.99";
	subnet = "255.255.255.0";
	gateway = "172.16.44.254";

	update_params();

	// ホワイトバランスはthresholdで設定されるので、
	// 無効な値を入れておく
	red = -1;
	green = -1;
	blue = -1;

	//デバグ用画像ファイル読み込み
	debugImage = cvLoadImage(FILE_DEBUG_IMAGE);
}

// --------------------------------------------------------------------------
// Camera::~Camera()
// デストラクタです。Cameraクラスを破棄する際に呼び出されます。
// --------------------------------------------------------------------------
Camera::~Camera()
{
	int changed = 0;
	int offsetChanged = 0;

	// カメラのパラメータが変更されたかをチェック
	if (gain != pConfig->getInt("CAMERA", "GAIN")) changed = 1;
	if (offset.x != pConfig->getInt("CAMERA", "OFFSET_X")) changed = 1;
	if (offset.y != pConfig->getInt("CAMERA", "OFFSET_Y")) changed = 1;
	if (offset.angle != pConfig->getInt("CAMERA", "OFFSET_ANGLE")) changed = 1;
	if (ip != pConfig->getStr("CAMERA", "IP")) changed = 1;
	if (subnet != pConfig->getStr("CAMERA", "SUBNET")) changed = 1;
	if (gateway != pConfig->getStr("CAMERA", "GATEWAY")) changed = 1;

	// 変更されていれば保存するか尋ねる
	if (changed) {
		if (MessageBox(NULL, "カメラのパラメータが変更されています\n変更を保存しますか？", "保存確認", MB_YESNO | MB_ICONWARNING | MB_TOPMOST) == IDYES) {
			// 保存
			offset.angle = offset.angle % 360;
			if (offset.angle < 0) offset.angle += 360;
			update_params(true);
		}
	}
}

void Camera::update_params(bool overwrite) {
	gain = pConfig->find_or_init("CAMERA", "GAIN", gain, "", overwrite);
	offset.x = pConfig->find_or_init("CAMERA", "OFFSET_X", offset.x, "", overwrite);
	offset.y = pConfig->find_or_init("CAMERA", "OFFSET_Y", offset.y, "", overwrite);
	offset.angle = pConfig->find_or_init("CAMERA", "OFFSET_ANGLE", offset.angle, "", overwrite);
	ip = pConfig->find_or_init("CAMERA", "IP", ip, "", overwrite);
	subnet = pConfig->find_or_init("CAMERA", "SUBNET", subnet, "", overwrite);
	gateway = pConfig->find_or_init("CAMERA", "GATEWAY", gateway, "", overwrite);
}


// --------------------------------------------------------------------------
// Camera::initialize(キャプチャサイズ)
// カメラの初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Camera::initialize(int size)
{
	printf("Init. Camera...");

	int system_count = 0; // counter available system objects
	int camera_count = 0; // counter available camera objects
	int pixelformatindex;

	pBGSystem = NULL;  // system pointer
	pBGCamera = NULL;  // camera pointer
	pBGImage = NULL;    // image pointer
	BGAPI_RESULT res = BGAPI_RESULT_FAIL;  // result handling definition

	state.cbSize = sizeof(BGAPI_FeatureState); // variable for Device Information
	cformat.cbSize = sizeof(BGAPIX_CameraImageFormat); // 4.3 variable for Parametrization
	formatlist.cbSize = sizeof(BGAPIX_TypeListINT); // 4.3 variable for Parametrization
	int formatindex; // 4.3 variable for Parametrization

	pformat.cbSize = sizeof(BGAPIX_CameraPixelFormat); // 4.3.2 variable for Pixelformat
	pixellist.cbSize = sizeof(BGAPIX_TypeListINT); // 4.3.2 variable for Pixelformat
	rangedint.cbSize = sizeof(BGAPIX_TypeRangeINT); // 4.3.3 variable for exposure
	int exposurevalue; // 4.3.3 variable for exposure

	packetsize.cbSize = sizeof(BGAPIX_TypeRangeINT); // variable for packetsize


	// 有効なシステムオブジェクトのカウント→オブジェクト生成
	//　→トレースログ設定→システム情報取得→オブジェクトオープン
	res = BGAPI::countSystems(&system_count);  // increments the system_count variable
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::countSystems Errorcode: %d system_count: %d\n", res, system_count);
		return 0;
	}

	if (system_count <= 0) {
		printf("Cannot find system, system_count : %d\n", system_count);
		return 0;
	}
	printf("Found system count : %d\n", system_count);

	int sys = 0;
	res = BGAPI::createSystem(sys, &pBGSystem);
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::createSystem Errorcode: %d System index: %d\n", res, sys);
		return 0;
	}

	//Camera information trace
	BGAPI::TraceObject * pTrace;
	pBGSystem->createTraceObject(&pTrace);
	pTrace->setTarget(BGAPI_TRACETARGET_FILE);
	pTrace->setTraceFileName("bgapi_tracefile.log", 19);
	pTrace->setOutputOptions(BGAPI_TRACEOUTPUTOPTION_NEWLINE | BGAPI_TRACEOUTPUTOPTION_TIMESTAMP | BGAPI_TRACEOUTPUTOPTION_TRACELEVEL);
	pTrace->setLevel(BGAPI_TRACELEVEL_ALL);
	pTrace->setMask(BGAPI_TRACEMASK_ERROR | BGAPI_TRACEMASK_WARNING | BGAPI_TRACEMASK_INFORMATION);
	pTrace->enableLogging(true);

	sysdeviceinfo.cbSize = sizeof(BGAPIX_SystemInfo);
	res = pBGSystem->getDeviceInformation(&state, &sysdeviceinfo); // check for GigE or 1394 IF
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::System::getDeviceInformation Errorcode: %d System index: %d\n", res, sys);
		return 0;
	}

	res = pBGSystem->open(); // pointer from createSystem
	if (res != BGAPI_RESULT_OK) {
		printf("BGAPI::System::open Errorcode: %d System index: %d\n", res, sys);
		return 0;
	}


	// 有効なカメラのカウント→カメラオブジェクト生成→カメラ情報取得
	//　→オブジェクトオープン
	printf("\n      Detecting Camera...\n");
	res = pBGSystem->countCameras(&camera_count); // increments the camera_count variable
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::System::countCameras Errorcode: %d camera_count: %d\n", res, camera_count);
		return 0;
	}
	int cam = 0;
	res = pBGSystem->createCamera(cam, &pBGCamera);
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::System::createCamera Errorcode: %d Camera index: % d\n", res, cam);
		return 0;
	}
	camdeviceinfo.cbSize = sizeof(BGAPIX_CameraInfo);
	res = pBGCamera->getDeviceInformation(&state, &camdeviceinfo); // check model and SN of camera
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::getDeviceInformation Errorcode: %d Camera index: %d\n", res, cam);
		return 0;
	}
	printf("Camera  Device Information:\n IP Address: %d.%d.%d.%d\n",
		camdeviceinfo.IP_Address[0], camdeviceinfo.IP_Address[1],
		camdeviceinfo.IP_Address[2], camdeviceinfo.IP_Address[3]
		);								// also IP address and firmware

	res = pBGCamera->open();
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::open Errorcode: %d Camera index: %d\n", res, cam);
		printf("過去の設定によりカメラとPCのIPが違うサブネットになっている場合は、PC側のIPアドレスの指定を一時的に消して再実行してください。\n");
		printf("（カメラのIPはBaumerのViewerのPersistent IPの設定項目でも変更できます）\n");
		return 0;
	}

	BGAPIX_TypeBOOL enable;
	enable.cbSize = sizeof(BGAPIX_TypeBOOL);
	BGAPIX_TypeArrayBYTE current_ip;
	current_ip.cbSize = sizeof(BGAPIX_TypeArrayBYTE);
	BGAPIX_TypeArrayBYTE current_subnetmask;
	current_subnetmask.cbSize = sizeof(BGAPIX_TypeArrayBYTE);
	BGAPIX_TypeArrayBYTE current_gateway;
	current_gateway.cbSize = sizeof(BGAPIX_TypeArrayBYTE);

	// Once this has been done, the IP information can be read out and displayed.
	res = pBGCamera->getGVSPersistentIP(&state, &enable, &current_ip, &current_subnetmask, &current_gateway);
	if (res != BGAPI_RESULT_OK) {
		printf("pCamera->getGVSPersistentIP Errorcode: %d\n", res);
		return 0;
	}

	printf("Persistent IP: %s\n", enable.bcur == true ? "Enabled" : "Disabled");
	printf("IP: %d.%d.%d.%d \n", current_ip.array[0], current_ip.array[1], current_ip.array[2], current_ip.array[3]);
	printf("Subnetmask %d.%d.%d.%d \n", current_subnetmask.array[0], current_subnetmask.array[1], current_subnetmask.array[2], current_subnetmask.array[3]);
	printf("Gateway %d.%d.%d.%d \n", current_gateway.array[0], current_gateway.array[1], current_gateway.array[2], current_gateway.array[3]);

	unsigned char config_ip[4];
	unsigned char config_subnetmask[4];
	unsigned char config_gateway[4];

	sscanf(ip.c_str(), "%hhu.%hhu.%hhu.%hhu", &config_ip[0], &config_ip[1], &config_ip[2], &config_ip[3]);
	sscanf(subnet.c_str(), "%hhu.%hhu.%hhu.%hhu", &config_subnetmask[0], &config_subnetmask[1], &config_subnetmask[2], &config_subnetmask[3]);
	sscanf(gateway.c_str(), "%hhu.%hhu.%hhu.%hhu", &config_gateway[0], &config_gateway[1], &config_gateway[2], &config_gateway[3]);

	if(enable.bcur != true || 
		config_ip[0] != current_ip.array[0] || config_ip[1] != current_ip.array[1] || config_ip[2] != current_ip.array[2] || config_ip[3] != current_ip.array[3] ||
		config_subnetmask[0] != current_subnetmask.array[0] || config_subnetmask[1] != current_subnetmask.array[1] || config_subnetmask[2] != current_subnetmask.array[2] || config_subnetmask[3] != current_subnetmask.array[3] ||
		config_gateway[0] != current_gateway.array[0] || config_gateway[1] != current_gateway.array[1] || config_gateway[2] != current_gateway.array[2] || config_gateway[3] != current_gateway.array[3])
	{
		printf("カメラのネットワーク設定を変更しています。。。\n");

		res = pBGCamera->setGVSPersistentIP(true, config_ip, config_subnetmask, config_gateway, 4);
		if (res != BGAPI_RESULT_OK) {
			printf("pCamera->setGVSPersistentIP Errorcode: %d\n", res);
			return 0;
		}
		// After that the IP information can be rechecked:
		res = pBGCamera->getGVSPersistentIP(&state, &enable, &current_ip, &current_subnetmask, &current_gateway);
		if (res != BGAPI_RESULT_OK) {
			printf("pCamera->getGVSPersistentIP Errorcode: %d\n", res);
			return 0;
		}

		printf("Persistent IP: %s\n", enable.bcur == true ? "Enabled" : "Disabled");
		printf("IP: %d.%d.%d.%d \n", current_ip.array[0], current_ip.array[1], current_ip.array[2], current_ip.array[3]);
		printf("Subnetmask %d.%d.%d.%d \n", current_subnetmask.array[0], current_subnetmask.array[1], current_subnetmask.array[2], current_subnetmask.array[3]);
		printf("Gateway %d.%d.%d.%d \n", current_gateway.array[0], current_gateway.array[1], current_gateway.array[2], current_gateway.array[3]);

		printf("カメラのネットワーク設定を変更しました。カメラの電源を切って、１０秒後に入れなおしてください。\n");
		return 0;
	}

	// カメラのパラメータ設定
	// イメージフォーマット設定
	res = pBGCamera->getImageFormat(&state, &formatlist); // check current image format
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::getImageFormat Errorcode: %d\n", res);
		return 0;
	}
	if (size == CAMERA_320x240){
		formatindex = 3; //ビニング 2×2  
	}
	else if (size == CAMERA_640x480){
		formatindex = 0;
	}
	res = pBGCamera->setImageFormat(formatindex); // set new image format
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::setImageFormat Errorcode: %d\n", res);
		return 0;
	}
	res = pBGCamera->getImageFormat(&state, &formatlist); // confirm new image format
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::getImageFormat Errorcode: %d\n", res);
		return 0;
	}

	// パケットサイズ設定
	res = pBGCamera->getPacketSize(&state, &packetsize);
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::getPacketSize Errorcode: %d\n", res);
		return 0;
	}
	res = pBGCamera->setPacketSize(3500);
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::setPacketSize Errorcode: %d\n", res);
		return 0;
	}

	res = pBGCamera->getPacketSize(&state, &packetsize);
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::getPacketSize Errorcode: %d\n", res);
		return 0;
	}

	// ピクセルフォーマット設定
	// 0: Mono8
	// 1: BayerRG8
	// 2: BayerRG12
	// 3: RGB8Packed
	// 4: BGR8Packed
	// 5: YUV411Packed
	// 6: YUV422Packed
	// 7: YUV444Packed
	res = pBGCamera->getPixelFormat(formatindex, &state, &pixellist); // check current pixelformat
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::getPixelFormat Errorcode: %d\n", res);
		return 0;
	}
	pixelformatindex = 4;   // ピクセルフォーマット選択
	res = pBGCamera->setPixelFormat(pixellist.array[pixelformatindex]);
	res = pBGCamera->getPixelFormat(formatindex, &state, &pixellist); // check current pixelformat
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::getPixelFormat Errorcode: %d\n", res);
		return 0;
	}
	printf("SetPixelFormat = %x \n", pixellist.current);


	// 露光時間の設定
	exposurevalue = 16000; // set exposure time to 16 msec
	res = pBGCamera->setExposure(exposurevalue); // set new value for exposure time
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::setExposure Errorcode: %d\n", res);
		return 0;
	}
	res = pBGCamera->getExposure(&state, &rangedint);
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::getExposure Errorcode: %d\n", res);
		return 0;
	}


	// ゲインの設定
	res = pBGCamera->setGain(gain);
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::setGain Errorcode: %d\n", res);
		return 0;
	}

	// バッファモードの設定
	BGAPIX_TypeListINT listint;
	BGAPIX_TypeINT intNumberofbuffer;
	BGAPIX_TypeRangeINT dataLen;
	listint.cbSize = sizeof(BGAPIX_TypeListINT);
	intNumberofbuffer.cbSize = sizeof(BGAPIX_TypeINT);
	dataLen.cbSize = sizeof(BGAPIX_TypeRangeINT);

	res = pBGCamera->getDataAccessMode(&state, &listint, &intNumberofbuffer);
	if (res != BGAPI_RESULT_OK)
	{
		printf("BGAPI::Camera::getDataAccessMode returned with errorcode %d\n", res);
	}
	int inputVal = 0;   //ノーマルインターンモード
	res = pBGCamera->setDataAccessMode((BGAPI_DataAccessMode)listint.array[inputVal], intNumberofbuffer.current);
	if (res != BGAPI_RESULT_OK)
	{
		printf("getDataAccessMode returned with errorcode %d\n", res);
	}
	res = pBGCamera->getDataAccessMode(&state, &listint, &intNumberofbuffer);
	if (res != BGAPI_RESULT_OK)
	{
		printf("BGAPI::Camera::getDataAccessMode returned with errorcode %d\n", res);
	}

	// カメラのFPSを20に固定（ethernetが遅れがちなので）
	res = pBGCamera->setFramesPerSecondsContinuous(0);
	if (res != BGAPI_RESULT_OK)
	{
		printf("BGAPI::Camera::setFramesPerSecondsContinuous returned with errorcode %d\n", res);
	}
	//create image object
	res = BGAPI::createImage(&pBGImage);
	if (res != BGAPI_RESULT_OK)
	{
		printf("BGAPI::createImage for Image 0 returned with errorcode %d\n", res);
	}
	res = pBGCamera->setImage(pBGImage);
	if (res != BGAPI_RESULT_OK)
	{
		printf("BGAPI::Camera::setImage for Image 0 returned with errorcode %d\n", res);
	}

	//　画像取得モードをポーリングに設定
	res = pBGCamera->setImagePolling(true);
	if (res != BGAPI_RESULT_OK)
	{
		printf("BGAPI::camera::setImagePolling error :%d\n", res);
	}

	res = pBGCamera->setStart(true);
	if (res != BGAPI_RESULT_OK) { // check for no errors
		printf("BGAPI::Camera::setStart Errorcode: %d\n", res);

	}

	// ホワイトバランスはthresholdで設定
	//res = pBGCamera->setWhiteBalance(true, red, green, blue);
	//if (res != BGAPI_RESULT_OK) { // check for no errors
	//	printf("BGAPI::Camera::setWhiteBalance Errorcode: %d\n", res);
	//}

	// 終わったよ
	printf("OK!\n");
	return 1;
}

// --------------------------------------------------------------------------
// Camera::getImage(画像)
// カメラから画像を取得
// 戻り値 IplImage* or NULL
// --------------------------------------------------------------------------
IplImage* Camera::getImage(int width, int height)
{
#if USE_CAMERA == 1
	const int img_w = width, img_h = height;
	const int trgt_w = CAMERA_WIDTH - (CAMERA_WIDTH / 320) * 8;
	const int trgt_h = CAMERA_HEIGHT - (CAMERA_HEIGHT / 240) * 5;
	const int cam_w = CAMERA_WIDTH, cam_h = CAMERA_HEIGHT;
	const int tmp_w = MAX(trgt_w, trgt_h), tmp_h = tmp_w;

	BGAPI_RESULT res = BGAPI_RESULT_OK;
	unsigned char* imagebuffer = NULL;
	int g_width = 0;
	int g_height = 0;

	int swc = 0;
	int hwc = 0;

	int timeout = 200;

	// カメラからイメージオブジェクトを取得
	res = pBGCamera->getImage(&pBGImage, timeout);
	if (res != BGAPI_RESULT_OK)
	{
		printf("BGAPI::Image::getImage Errorcode: %d \n", res);
	}

	// イメージオブジェクトの番号取得
	/*res = pBGImage->getNumber(&swc, &hwc);
	if (res != BGAPI_RESULT_OK)
	{
	printf("BGAPI::Image::getNumber Errorcode: %d \n", res);
	}*/

	// イメージデータの最初のポインタを取得
	res = pBGImage->get(&imagebuffer);
	if (res != BGAPI_RESULT_OK)
	{
		printf("pBGImage->get failed with %d\n", res);
		return NULL;
	}
	else
	{
		// 画像サイズ取得
		res = pBGImage->getSize(&g_width, &g_height);
		if (res != BGAPI_RESULT_OK)
		{
			printf("BGAPI::Image::getSize Errorcode: %d", res);
		}

		// 作業用イメージ構造体
		IplImage *rawCamera = cvCreateImage(cvSize(cam_w, cam_h), IPL_DEPTH_8U, 3);	// カメラからの生画像
		//IplImage *bayertorgbCamera = cvCreateImage(cvSize(cam_w, cam_h), IPL_DEPTH_8U, 3);
		IplImage *cutImage = cvCreateImage(cvSize(trgt_w, trgt_h), IPL_DEPTH_8U, 3);
		//IplImage *resizeCamera = cvCreateImage(cvSize(trgt_w, trgt_h), IPL_DEPTH_8U, 3);
		IplImage *resizetmpCamera = cvCreateImage(cvSize(trgt_w, trgt_h), IPL_DEPTH_8U, 3);	// リサイズ用テンポラリ
		IplImage *tmpCamera = cvCreateImage(cvSize(tmp_w, tmp_h), IPL_DEPTH_8U, 3);	// 



		//unsigned char* transformbuffer = NULL;
		//int transformbufferLen = 0;

		//res = pBGImage->setDestinationPixelFormat(BGAPI_PIXTYPE_BGR8_PACKED);
		//if (res != BGAPI_RESULT_OK)
		//{
		//	printf("setDestinationPixelFormat Error code: %d\n", res);
		//	//return NULL;
		//}

		//res = pBGImage->getTransformBufferLength(&transformbufferLen);
		//if (res != BGAPI_RESULT_OK)
		//{
		//	printf("setDestinationPixelFormat Error code: %d\n", res);
		//	//return NULL;
		//}

		//unsigned char *transformBuffer = (unsigned char *) new unsigned char[transformbufferLen + 16];

		//res = pBGImage->doTransform(imagebuffer, transformbufferLen);
		//if (res != BGAPI_RESULT_OK)
		//{
		//	printf("doTransform Error code: %d\n", res);
		//	//delete[] transformBuffer;
		//	//return NULL;
		//}


		// OpenCVに画像を渡す
		rawCamera->imageData = (char *)imagebuffer;

		// BayerBGからRGBに変換
		//cvConvertImage(rawCamera, bayertorgbCamera, CV_BayerRG2RGB);
		//cvShowImage("rawcamera",rawCamera);
		//cvShowImage("rgbcamera", bayertorgbCamera);

		// 切り取り領域を指定
		cvSetImageROI(rawCamera, cvRect(0, 0, trgt_w, trgt_h));
		//cvSetImageROI(bayertorgbCamera, cvRect(0, 0, 640, 480));

		// 切り取り
		cvCopy(rawCamera, cutImage, NULL);
		//cvCopy(bayertorgbCamera, cutImage, NULL);
		//cvReleaseImage(&bayertorgbCamera);

		// 結果を戻す
		//rawCamera = cvCloneImage(cutImage);
		//cvReleaseImage(&cutImage);
		cvResetImageROI(rawCamera);

		//unsigned char* transformbuffer = NULL;
		//int transformbufferLen = 0;

		//res = pBGImage->setDestinationPixelFormat(BGAPI_PIXTYPE_BGR8_PACKED);
		//if (res != BGAPI_RESULT_OK)
		//{
		//	printf("setDestinationPixelFormat Error code: %d\n", res);
		//	//return NULL;
		//}

		//res = pBGImage->getTransformBufferLength(&transformbufferLen);
		//if (res != BGAPI_RESULT_OK)
		//{
		//	printf("setDestinationPixelFormat Error code: %d\n", res);
		//	//return NULL;
		//}

		//unsigned char *transformBuffer = (unsigned char *) new unsigned char[transformbufferLen + 16];

		//IplImage* imTransform;
		//imTransform->imageData = (char *)transformBuffer;


		//cvConvertImage(cutImage, resizeCamera, CV_BayerRG2BGR);

		// BGRからRGBに変更 cvConvertImage(resizeCamera, resizeCamera, CV_CVTIMG_SWAP_RB);
		//cvConvertImage(rawCamera, rawCamera, CV_CVTIMG_SWAP_RB);
		//cvConvertImage(cutImage, cutImage, CV_CVTIMG_SWAP_RB);

		// リサイズ済画像構造体にカット画像をコピー
		//IplImage *resizeCamera = cvCloneImage(rawCamera);
		IplImage *resizeCamera = cvCloneImage(cutImage);
		cvReleaseImage(&cutImage);

		// リサイズ
		cvResize(resizeCamera, resizetmpCamera, CV_INTER_NN);


		cvZero(tmpCamera);
		cvSetImageROI(tmpCamera, cvRect((tmp_w - trgt_w) / 2, (tmp_h - trgt_h) / 2, trgt_w, trgt_h));
		cvCopy(resizetmpCamera, tmpCamera);
		cvResetImageROI(tmpCamera);
		cvReleaseImage(&rawCamera);
		cvReleaseImage(&resizeCamera);
		cvReleaseImage(&resizetmpCamera);


		// 反転(鏡に映しているため)
		cvFlip(tmpCamera, tmpCamera);

		// 回転
		IplImage *clnCamera = cvCloneImage(tmpCamera);
		CvMat *rotation = cvCreateMat(2, 3, CV_32FC1);
		CvPoint2D32f center = cvPoint2D32f(tmp_w / 2, tmp_h / 2);
		cv2DRotationMatrix(center, offset.angle, 1.0, rotation);
		cvWarpAffine(clnCamera, tmpCamera, rotation);
		cvReleaseMat(&rotation);
		cvReleaseImage(&clnCamera);

		// ROIで切り抜き
		CvRect ROI = cvRect((tmp_w - img_w) / 2 + offset.x, (tmp_h - img_h) / 2 + offset.y, img_w, img_h);
		if (ROI.x < 0) ROI.x = 0;
		if (ROI.y < 0) ROI.y = 0;
		if (ROI.x > tmp_w - img_w) ROI.x = tmp_w - img_w;
		if (ROI.y > tmp_h - img_h) ROI.y = tmp_h - img_h;
		cvSetImageROI(tmpCamera, ROI);
		//cvMorphologyEx(tmpCamera, tmpCamera, NULL, NULL, CV_MOP_CLOSE, 1);
		//cvMorphologyEx(tmpCamera, tmpCamera, NULL, NULL, CV_MOP_OPEN, 1);

		res = pBGCamera->setImage(pBGImage);
		if (res != BGAPI_RESULT_OK)
		{
			printf("setImage Errorcode: %d \n", res);
		}

		/* 0605 リサイズ画像に変更end*/

		return tmpCamera;
	}
#elif USE_CAMERA == 0
	//デバッグ用のテスト画像を取得する
	return getImageDebug(width, height);
#endif

}


// --------------------------------------------------------------------------
// Camera::getImageDebug(画像)
// ローカルフォルダからサンプル画像を取得
// Baumerを使用せずにデバグしたいときに使います
// 戻り値 IplImage* or NULL
// --------------------------------------------------------------------------
IplImage* Camera::getImageDebug(int width, int height)
{
	int dbg_w = debugImage->width, dbg_h = debugImage->height;

	const int img_w = width, img_h = height;
	const int trgt_w = dbg_w - (dbg_w / 320) * 8;
	const int trgt_h = dbg_h - (dbg_h / 240) * 5;
	const int cam_w = dbg_w, cam_h = dbg_h;
	const int tmp_w = MAX(trgt_w, trgt_h), tmp_h = tmp_w;

	int swc = 0;
	int hwc = 0;

	// 作業用イメージ構造体
	IplImage *cutImage = cvCreateImage(cvSize(trgt_w, trgt_h), IPL_DEPTH_8U, 3);
	IplImage *resizetmpCamera = cvCreateImage(cvSize(trgt_w, trgt_h), IPL_DEPTH_8U, 3);	//リサイズ用テンポラリ
	IplImage *tmpCamera = cvCreateImage(cvSize(tmp_w, tmp_h), IPL_DEPTH_8U, 3);

	//リサイズ
	cvResize(debugImage, cutImage);

	// リサイズ済画像構造体にカット画像をコピー
	IplImage *resizeCamera = cvCloneImage(cutImage);
	cvReleaseImage(&cutImage);

	// リサイズ
	cvResize(resizeCamera, resizetmpCamera, CV_INTER_NN);

	cvZero(tmpCamera);
	cvSetImageROI(tmpCamera, cvRect((tmp_w - trgt_w) / 2, (tmp_h - trgt_h) / 2, trgt_w, trgt_h));
	cvCopy(resizetmpCamera, tmpCamera);

	//メモリ解放
	cvResetImageROI(tmpCamera);
	cvReleaseImage(&resizeCamera);
	cvReleaseImage(&resizetmpCamera);

	// 反転(鏡に映しているため)
	cvFlip(tmpCamera, tmpCamera);

	// 回転
	IplImage *clnCamera = cvCloneImage(tmpCamera);
	CvMat *rotation = cvCreateMat(2, 3, CV_32FC1);
	CvPoint2D32f center = cvPoint2D32f(tmp_w / 2, tmp_h / 2);
	cv2DRotationMatrix(center, offset.angle, 1.0, rotation);
	cvWarpAffine(clnCamera, tmpCamera, rotation);
	cvReleaseMat(&rotation);
	cvReleaseImage(&clnCamera);

	// ROIで切り抜き
	CvRect ROI = cvRect((tmp_w - img_w) / 2 + offset.x, (tmp_h - img_h) / 2 + offset.y, img_w, img_h);
	if (ROI.x < 0) ROI.x = 0;
	if (ROI.y < 0) ROI.y = 0;
	if (ROI.x > tmp_w - img_w) ROI.x = tmp_w - img_w;
	if (ROI.y > tmp_h - img_h) ROI.y = tmp_h - img_h;
	cvSetImageROI(tmpCamera, ROI);

	return tmpCamera;
}

// --------------------------------------------------------------------------
// Camera::setWhiteBalance(ホワイトバランス赤, ホワイトバランス青)
// ホワイトバランス設定
// 戻り値 なし
// --------------------------------------------------------------------------
void Camera::setWhiteBalance(float red, float green, float blue)
{
#if USE_CAMERA
	// 上限・下限
	if (red > MAX_WB) red = MAX_WB;
	if (red < MIN_WB) red = MIN_WB;
	if (green > MAX_WB) green = MAX_WB;
	if (green < MIN_WB) green = MIN_WB;
	if (blue > MAX_WB) blue = MAX_WB;
	if (blue < MIN_WB) blue = MIN_WB;

	if(this->red != red || this->green != green || this->blue != blue){
		// 代入
		this->red = red;
		this->green = green;
		this->blue = blue;

		// 値を設定
		int res = pBGCamera->setWhiteBalance(true, this->red, this->green, this->blue);
		if (res != BGAPI_RESULT_OK) { // check for no errors
			printf("BGAPI::Camera::setWhiteBalance Errorcode: %d\n", res);

		}
	}
#endif
}

// --------------------------------------------------------------------------
// Camera::finalize(引数なし)
// カメラの終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Camera::finalize()
{
	// カメラ停止
	BGAPI::releaseImage(pBGImage);
	pBGSystem->release();
}
