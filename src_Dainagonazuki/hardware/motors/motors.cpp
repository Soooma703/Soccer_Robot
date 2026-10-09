#include "./Motors.h"
#include "../hardware.h"

// --------------------------------------------------------------------------
// Motors::Motors()
// コンストラクタです。Motorsクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Motors::Motors(Config::Manager *pConfig) : MusashiPlayerBase(pConfig)
{
    // デバイスハンドルの初期化
	keyHandle = NULL;
    //for (int i = 0; i < MOTOR_NUM; i++) motors[i] = NULL;

    // 各モータの設定
    for (int i = 0; i < MOTOR_NUM; i++) {
        char name[16];
        sprintf(name, "MOTOR%d", i);
		//ports[i] = pConfig->find_or_init(name, "PORT", 0, "");
		nodes[i] = pConfig->find_or_init(name, "NODE_ID", i+1, "");
		//baudrates[i] = pConfig->find_or_init(name, "BAUDRATE", 1000000, "");
		//timeouts[i] = pConfig->find_or_init(name, "TIMEOUT", 500, "");
		maxSpeeds[i] = pConfig->find_or_init(name, "MAX_SPEED", 12000, "");
		gearRatios[i] = pConfig->find_or_init(name, "GEAR_RATIO", 12, "");
    }
}

// --------------------------------------------------------------------------
// Motors::~Motors()
// デストラクタです。Motorsクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Motors::~Motors()
{
}

// --------------------------------------------------------------------------
// Motors::initialize(引数なし)
// 初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Motors::initialize(void)
{
    printf("Init. Motors...");

	char deviceName[16] = { '\0' };
	char protocolStackName[16] = { '\0' };
	char interfaceName[16] = { '\0' };
	char portName[16] = { '\0' };
	DWORD baudrate = 0;
	DWORD timeout = 0;
	WORD node = 0;
	DWORD errorCode = 0;

	// ポートを開く
	if (!VCS_FindDeviceCommunicationSettings(
		&keyHandle,
		deviceName,
		protocolStackName,
		interfaceName,
		portName,
		(WORD)256,
		&baudrate, &timeout, &node, 1, &errorCode));


    // デバイスを開く
    for (int i = 0; i < MOTOR_NUM; i++) {
        DWORD error;

        // ポートを開く
		//char portName[256];
		//sprintf(portName, "USB%d", ports[i]);
  //      motors[i] = VCS_OpenDevice("EPOS2", "MAXON SERIAL V2", "USB", portName, &error);
  //      if (motors[i] == NULL) {
  //          printf("ERROR: VCS_OpenDevice() failed. (%s, %d)\n", __FILE__, __LINE__);
		//	showError(error); //エラー内容の参照
  //          return 0;
  //      }

        // 接続設定
        /*if (!VCS_SetProtocolStackSettings(motors[i], baudrates[i], timeouts[i], &error)) {
            printf("ERROR: VCS_SetProtocolStackSettings() failed. (%s, %d)\n", __FILE__, __LINE__);
			showError(error);
            return 0;
        }*/

        // エラークリア
        if (!VCS_ClearFault(keyHandle, nodes[i], &error)) {
            printf("ERROR: VCS_ClearFault() failed. (%s, %d)\n", __FILE__, __LINE__);
            return 0;
        }

        // 有効化
        if (!VCS_SetEnableState(keyHandle, nodes[i], &error)) {
            printf("ERROR: VCS_SetEnableState() failed. (%s, %d)\n", __FILE__, __LINE__);
            return 0;
        }

        // 速度制御モードに切り替え
        if (!VCS_SetOperationMode(keyHandle, nodes[i], OMD_PROFILE_VELOCITY_MODE, &error)) {
            printf("ERROR: VCS_SetOperationMode(PROFILE_VELOCITY_MODE) failed. (%s, %d)\n", __FILE__, __LINE__);
            return 0
				;
        }
    }

    // 完了
    printf("OK!\n");

    return 1;
}







// --------------------------------------------------------------------------
// Motors::initialize(引数なし)
// 初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
void Motors::enable(void)
{
    // デバイスを開く
    for (int i = 0; i < MOTOR_NUM; i++) {
        DWORD error;

		if (keyHandle) {
			// 有効化
			if (!VCS_SetEnableState(keyHandle, nodes[i], &error)) {
				printf("ERROR: VCS_SetEnableState() failed. (%s, %d)\n", __FILE__, __LINE__);
				//return;
			}
		}
	}
}

void Motors::disable(void)
{
    // デバイスを開く
    for (int i = 0; i < MOTOR_NUM; i++) {
        DWORD error;

		if (keyHandle) {
			// 無効化
			if (!VCS_SetDisableState(keyHandle, nodes[i], &error)) {
				printf("ERROR: VCS_SetDisableState() failed. (%s, %d)\n", __FILE__, __LINE__);
				//return;
			}
		}
	}
}




// --------------------------------------------------------------------------
// Motors::setSpeed(X速度, Y速度, 角速度)
// 車輪の速度を設定します
// 戻り値 なし
// --------------------------------------------------------------------------
void Motors::setSpeed(double vx, double vy, double vr, int &r1, int &r2, int &r3, mutex &mtx)
{
	//モータの数を土台用に変更
	int MOTOR_NUM_BASE = 3;

    // 速度→RPM変換
    double rpm[MOTOR_NUM] = {0};
    
    //三輪用
    rpm[0] = -1 * V_TO_RPM * gearRatios[0] * ( SQRT3 * vx * 0.5 + vy * 0.5 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
    rpm[1] = -1 * V_TO_RPM * gearRatios[1] * (-SQRT3 * vx * 0.5 + vy * 0.5 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
    rpm[2] = -1 * V_TO_RPM * gearRatios[2] * (                         -vy + WHEEL_LENGTH * vr) / WHEEL_RADIUS;

    ////四輪用
    //rpm[0] = V_TO_RPM * gearRatios[0] * (-0.5 * SQRT2 + 0.5 * SQRT2 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
    //rpm[1] = V_TO_RPM * gearRatios[1] * (-0.5 * SQRT2 - 0.5 * SQRT2 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
    //rpm[2] = V_TO_RPM * gearRatios[2] * ( 0.5 * SQRT2 - 0.5 * SQRT2 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
    //rpm[3] = V_TO_RPM * gearRatios[3] * ( 0.5 * SQRT2 + 0.5 * SQRT2 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;

    // 正規化
    double max_rpm = maxSpeeds[0], min_rpm = maxSpeeds[0];
    for (int i = 0; i < MOTOR_NUM_BASE; i++) {
        if (fabs(rpm[i]) > max_rpm) max_rpm = fabs(rpm[i]);
        if (abs(maxSpeeds[i]) < min_rpm) min_rpm = maxSpeeds[i];
    }
    if (max_rpm > min_rpm) {
        for (int i = 0; i < MOTOR_NUM_BASE; i++) rpm[i] *= min_rpm / max_rpm;
    }

	// スレッドアンロック
	//mtx.unlock();

    // 速度指令
    for (int i = 0; i < MOTOR_NUM_BASE; i++) {
        if (keyHandle) {
            DWORD error;
            //VCS_MoveWithVelocity(motors[i], nodes[i], (int)rpm[i], &error);
			VCS_MoveWithVelocity(keyHandle, nodes[i], (long)rpm[i], &error);
			//printf("command %f\n",rpm[i]);
        }
    }
	r1 = (int)rpm[0];
	r2 = (int)rpm[1];
	r3 = (int)rpm[2];
	// スレッドロック
	//mtx.lock();
}


//// --------------------------------------------------------------------------
//// Motors::setSpeed(X速度, Y速度, 角速度)
//// 車輪の速度を設定します
//// 戻り値 なし
//// --------------------------------------------------------------------------
//void Motors::setSpeed(double vx, double vy, double vr, int &r1, int &r2, int &r3, mutex &mtx)
//{
//	//モータの数を土台用に変更
//	int MOTOR_NUM_BASE = 3;
//
//	// 速度→RPM変換
//	double n_rpm[MOTOR_NUM] = { 0 };
//	double rpm[MOTOR_NUM] = { 0 };
//
//	static int m_flag = 0;
//	int motor_T = 1000000;
//
//	// タイマー
//	static double time_m;
//	static double time_t;
//
//	if(m_flag == 0){
//		time_m = muGetTickCount();
//
//	}
//	if (muGetTickCount() - time_m < 100000000){
//		m_flag = 1;
//	}
//
//	else if(m_flag == 1){
//		time_t = muGetTickCount() - time_m;
//
//		//三輪用
//		n_rpm[0] = -1 * V_TO_RPM * gearRatios[0] * (SQRT3 * vx * 0.5 + vy * 0.5 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
//		n_rpm[1] = -1 * V_TO_RPM * gearRatios[1] * (-SQRT3 * vx * 0.5 + vy * 0.5 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
//		n_rpm[2] = -1 * V_TO_RPM * gearRatios[2] * (-vy + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
//
//		//1次遅れ系
//		rpm[0] = n_rpm[0] - exp(-time_t / motor_T);
//		rpm[1] = n_rpm[1] - exp(-time_t / motor_T);
//		rpm[2] = n_rpm[2] - exp(-time_t / motor_T);
//
//		//printf("AAAAA");
//	}
//	else{
//
//	}
//
//	////四輪用
//	//rpm[0] = V_TO_RPM * gearRatios[0] * (-0.5 * SQRT2 + 0.5 * SQRT2 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
//	//rpm[1] = V_TO_RPM * gearRatios[1] * (-0.5 * SQRT2 - 0.5 * SQRT2 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
//	//rpm[2] = V_TO_RPM * gearRatios[2] * ( 0.5 * SQRT2 - 0.5 * SQRT2 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
//	//rpm[3] = V_TO_RPM * gearRatios[3] * ( 0.5 * SQRT2 + 0.5 * SQRT2 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
//
//	// 正規化
//	double max_rpm = maxSpeeds[0], min_rpm = maxSpeeds[0];
//	for (int i = 0; i < MOTOR_NUM_BASE; i++) {
//		if (fabs(rpm[i]) > max_rpm) max_rpm = fabs(rpm[i]);
//		if (abs(maxSpeeds[i]) < min_rpm) min_rpm = maxSpeeds[i];
//	}
//	if (max_rpm > min_rpm) {
//		for (int i = 0; i < MOTOR_NUM_BASE; i++) rpm[i] *= min_rpm / max_rpm;
//	}
//
//	// スレッドアンロック
//	//mtx.unlock();
//
//	// 速度指令
//	for (int i = 0; i < MOTOR_NUM_BASE; i++) {
//		if (motors[i]) {
//			DWORD error;
//			//VCS_MoveWithVelocity(motors[i], nodes[i], (int)rpm[i], &error);
//			VCS_MoveWithVelocity(motors[i], nodes[i], (long)rpm[i], &error);
//			//printf("command %f\n",rpm[i]);
//		}
//	}
//
//	r1 = (int)rpm[0];
//	r2 = (int)rpm[1];
//	r3 = (int)rpm[2];
//	// スレッドロック
//	//mtx.lock();
//}


// --------------------------------------------------------------------------
// Motors::setFingerSpeed(X速度, Y速度, 角速度)
// フィンガーの車輪の速度を設定します
// 戻り値 なし
// --------------------------------------------------------------------------
void Motors::setFingerSpeed(int commnad, double rpmr, double rpml, mutex &mtx)
{
	static int last_left = 0, last_right = 0;
    // 速度→RPM変換
    double rpm[MOTOR_NUM] = {0};
	
	//Right finger
	rpm[3]	= rpmr;
	//Left finger
	rpm[4]	= rpml;

    // 正規化(意味不明)
    double max_rpm = maxSpeeds[3], min_rpm = maxSpeeds[3];
    for (int i = 3; i < MOTOR_NUM; i++) {
        if (fabs(rpm[i]) > max_rpm) max_rpm = fabs(rpm[i]);
        if (abs(maxSpeeds[i]) < min_rpm) min_rpm = maxSpeeds[i];
    }
	if (max_rpm > min_rpm) {
        for (int i = 3; i < MOTOR_NUM; i++) rpm[i] *= min_rpm / max_rpm;
    }

	//ロボットの状態に合わせてフィンガーの動きを変更
	if (commnad == FINGER_CLOSE) {
		for (int i = 3; i < MOTOR_NUM; i++) rpm[i] = 0;	// 停止
	}
	if (commnad == FINGER_OPEN) {
	}
	if (commnad == FINGER_STOP){
		for (int i = 3; i < MOTOR_NUM; i++) rpm[i] = 0;	// 停止
	}

	if (MOTOR_NUM > 3){
		// 速度指令
		for (int i = 3; i < MOTOR_NUM; i++) {
			if (keyHandle) {
				DWORD error;
				VCS_MoveWithVelocity(keyHandle, nodes[i], (long)rpm[i], &error);
			}
		}
	}
}

// --------------------------------------------------------------------------
// Motors::getSpeed(X速度, Y速度, 角速度)
// 車輪の速度を取得します 
// 2016/06/18 回転数保存機能追加
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Motors::getSpeed(double &vx, double &vy, double &vr, int &r1, int &r2, int &r3, int &r4, int &r5, mutex &mtx)
{
	//モータの数を土台用に変更
	int MOTOR_NUM_BASE = 3;
    //// 回転数[rpm]取得
    //long rpm[MOTOR_NUM] = {0};
    //for (int i = 0; i < MOTOR_NUM; i++) {
    //    if (motors[i]) {
    //        DWORD error;
    //        VCS_GetVelocityIs(motors[i], nodes[i], &rpm[i], &error);
    //    }
    //}

    //// RPM→速度変換
    //vx = WHEEL_RADIUS * (SQRT3 * rpm[0] - SQRT3 * rpm[1]) / 3.0;
    //vy = WHEEL_RADIUS * (rpm[0] + rpm[1] - 2.0 * rpm[2]) / 3.0;
    //vr = WHEEL_RADIUS * (rpm[0] + rpm[1] + rpm[2]) / WHEEL_LENGTH / 3.0;
    //

    //return 1;


	int count = 0;

		// スレッドアンロック
		//mtx.unlock();
		
		// 回転数[rpm]取得
		double r_rpm[MOTOR_NUM] = {0}; //生データ
		double rpm[MOTOR_NUM]   = {0}; //変速後
		for (int i = 0; i < MOTOR_NUM; i++) {
			if (keyHandle) {
				DWORD error;
				long tmp = 0;
				if (VCS_GetVelocityIs(keyHandle, nodes[i], &tmp, &error)) {
					if (abs(tmp) < maxSpeeds[i]) {
						r_rpm[i] = (double)tmp;

						rpm[i] = r_rpm[i] / (-gearRatios[i] * V_TO_RPM);
						count++;
					}
				}
			}
		}
		// スレッドロック
		//mtx.lock();

		// 回転数保存
		r1 = (int)r_rpm[0];
		r2 = (int)r_rpm[1];
		r3 = (int)r_rpm[2];
		r4 = (int)r_rpm[3];
		r5 = (int)r_rpm[4];

		// RPM→速度変換
		//vx = WHEEL_RADIUS * (SQRT3 * rpm[0] - SQRT3 * rpm[1]) / 3.0;
		//vy = WHEEL_RADIUS * (rpm[0] + rpm[1] - 2.0 * rpm[2]) / 3.0;
		//vr = WHEEL_RADIUS * (rpm[0] + rpm[1] + rpm[2]) / WHEEL_LENGTH / 3.0;
        vy = (WHEEL_RADIUS * (rpm[0] + rpm[1] - 2.0 * rpm[2])) / 3.0;
        vx = (WHEEL_RADIUS * (rpm[0] - rpm[1])) / SQRT3;
        vr = (WHEEL_RADIUS * rpm[2] + vy) / WHEEL_LENGTH;

		//printf("vx = %3.2f, vy = %3.2f, vr = %3.2f\n", vx, vy, vr);

		//// RPM→速度変換
		//vx = WHEEL_RADIUS * (-1 * SQRT3 * rpm[0] + SQRT3 * rpm[1]) / 3.0;
		//vy = WHEEL_RADIUS * (-1 * rpm[0] - rpm[1] + 2.0 * rpm[2]) / 3.0;
		//vr = WHEEL_RADIUS * (-1 * rpm[0] - rpm[1] - rpm[2]) / WHEEL_LENGTH / 3.0;


		/*vx = (-SQRT2 * rpm[0] - SQRT2 * rpm[1] + SQRT2 * rpm[2] + SQRT2 * rpm[3]) / 4.0 * WHEEL_RADIUS / V_TO_RPM;
		vy = (-SQRT2 * rpm[0] + SQRT2 * rpm[1] + SQRT2 * rpm[2] - SQRT2 * rpm[3]) / 4.0 * WHEEL_RADIUS / V_TO_RPM;
		vr = (  -1.0 * (rpm[0] + rpm[1] + rpm[2] + rpm[3]) / WHEEL_LENGTH)        / 4.0 * WHEEL_RADIUS / V_TO_RPM;*/

		//vx=vy=vr=0;

		return (count > 0);
}

// --------------------------------------------------------------------------
// Motors::getCurrent(番号)
// 電流値を取得
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Motors::getCurrent(int num)
{
	int count = 0;
	int current = 0;
	if (keyHandle) {
		DWORD error;
		short tmp = 0;
		if (VCS_GetCurrentIs(keyHandle, nodes[num], &tmp, &error)) {
			current = (int)tmp;
			//printf("num = %d  current = %d \n", num, current);
			count++;
		}
	}

	if (count != 0){
		return current;
	}
	else{
		return 0;
	}
}

// --------------------------------------------------------------------------
// Motors::getFingerSpeed(X速度, Y速度, 角速度)
// ファインがーの車輪の速度を取得します
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Motors::getFingerSpeed(double &vx, double &vy, double &vr, mutex &mtx)
{
	//mtx.unlock();
	 //2014/07/01現在ではどこにも使ってない
	int count = 0;
	if (MOTOR_NUM > 3){
		// 回転数[rpm]取得
		double rpm[MOTOR_NUM] = { 0 };
		for (int i = 3; i < MOTOR_NUM; i++) {
			if (keyHandle) {
				DWORD error;
				long tmp = 0;
				if (VCS_GetVelocityIs(keyHandle, nodes[i], &tmp, &error)) {
					if (abs(tmp) < maxSpeeds[i]) {
						rpm[i] = (double)tmp;
						//printf("real = %f\n", rpm[i]);
						rpm[i] /= -gearRatios[i] * V_TO_RPM;
						count++;
					}
				}
			}
		}
	}
	//mtx.lock();
		// RPM→速度変換
        //vy = (WHEEL_RADIUS * (rpm[0] + rpm[1] - 2.0 * rpm[2])) / 3.0;
        //vx = (WHEEL_RADIUS * (rpm[0] - rpm[1])) / SQRT3;
        //vr = (WHEEL_RADIUS * rpm[2] + vy) / WHEEL_LENGTH;

		return (count > 0);
}

// --------------------------------------------------------------------------
// Motors::finalize(引数なし)
// 終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Motors::finalize(void)
{
    printf("Motors...");
	Motors::disable();
    // 終了
    for (int i = 0; i < MOTOR_NUM; i++) {
        if (keyHandle) {
            DWORD error;
            VCS_HaltVelocityMovement(keyHandle, nodes[i], &error);
            VCS_CloseDevice(keyHandle, &error);
        }
    }

    printf("Closed.\n");
}


// --------------------------------------------------------------------------
// Motors::showError(DWORD error)
// EPOSのエラーコードからエラー内容を参照してprintf
// 戻り値 なし
// --------------------------------------------------------------------------
void Motors::showError(DWORD error)
{
	char strError[256] = { '\0' };
	VCS_GetErrorInfo(error, strError, sizeof(strError));
	printf("ErrorInfo : %s\n", strError);
}