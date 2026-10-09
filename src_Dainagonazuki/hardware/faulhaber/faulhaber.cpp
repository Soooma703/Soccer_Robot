#include ".\faulhaber.h"

// --------------------------------------------------------------------------
// Faulhaber::Faulhaber()
// コンストラクタです。Faulhaberクラスを生成する際に呼ばれます
// --------------------------------------------------------------------------
Faulhaber::Faulhaber()
{
    // サーボ状態
    servo = 0;

    // 実速度
    rx = ry = rr = 0.0;

    // 各モータの設定
    for (int i = 0; i < 3; i++) {
        char name[16];
        sprintf(name, "MOTOR%d", i);
        port[i]         = muIniGet(name, "PORT");
        baud[i]         = muIniGet(name, "BAUD");
        maxSpeed[i]     = muIniGet(name, "MAX_SPEED");
        pGain[i]        = muIniGet(name, "P_GAIN");
        iGain[i]        = muIniGet(name, "I_GAIN");
        acceralation[i] = muIniGet(name, "ACCERALATION");
        gearRatio[i]    = muIniGet(name, "GEAR_RATIO");
    }
}

// --------------------------------------------------------------------------
// Faulhaber::~Faulhaber()
// デストラクタです。Faulhaberクラスを破棄する際に呼ばれます
// --------------------------------------------------------------------------
Faulhaber::~Faulhaber()
{
}

// --------------------------------------------------------------------------
// Faulhaber::initialize(引数なし)
// 初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Faulhaber::initialize(void)
{
    printf("Init. Faulhaber...");

    for (int i = 0; i < 3; i++) {
        // ポートを開く
        if (!motor[i].open(port[i], baud[i])) {
            printf("COM%d initialize error. \n", port[i]);
            return 0;
        }
        else {
            // 初期化
            //motor[i].send("FCONFIG\n");

            // パラメータ設定
            motor[i].send("SOR0\n");
            motor[i].send("ENCRES%d\n", 2048);
            motor[i].send("LCC%d\n", 4000);
            motor[i].send("LPC%d\n", 7000);
            motor[i].send("SP%d\n",  maxSpeed[i]);
            motor[i].send("POR%d\n", pGain[i]);
            motor[i].send("I%d\n",   iGain[i]);
            motor[i].send("AC%d\n",  acceralation[i]);
            motor[i].send("MV0\n");
            motor[i].send("V0\n");
            motor[i].send("EEPSAV\n");
        }
    }

    // 完了
    printf("OK!\n");

    return 1;
}

// --------------------------------------------------------------------------
// Faulhaber::finalize(引数なし)
// 終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Faulhaber::finalize(void)
{
    printf("Faulhaber...");

    // 停止させる
    for (int i = 0; i < 3; i++) motor[i].send("V0\n");

    // ちょっと待つ
    Sleep(500);

    // 閉じる
    for (int i = 0; i < 3; i++) motor[i].close();

    printf("Closed.\n");
}

// --------------------------------------------------------------------------
// Faulhaber::setSpeed(X速度, Y速度, 角速度)
// 車輪の速度を設定します
// 戻り値 なし
// --------------------------------------------------------------------------
void Faulhaber::setSpeed(double vx, double vy, double vr)
{
    // 回転数を計算
    double rpm[3];
    rpm[0] = V_TO_RPM * gearRatio[0] * ( SQRT3 * vx * 0.5 + vy * 0.5 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
    rpm[1] = V_TO_RPM * gearRatio[1] * (-SQRT3 * vx * 0.5 + vy * 0.5 + WHEEL_LENGTH * vr) / WHEEL_RADIUS;
    rpm[2] = V_TO_RPM * gearRatio[2] * (                         -vy + WHEEL_LENGTH * vr) / WHEEL_RADIUS;

    // 正規化
    double max_rpm = maxSpeed[0], min_rpm = maxSpeed[0];
    for (int i = 0; i < 3; i++) {
        if (fabs(rpm[i]) > max_rpm) max_rpm = fabs(rpm[i]);
        if (abs(maxSpeed[i]) < min_rpm) min_rpm = maxSpeed[i];
    }
    if (max_rpm > min_rpm) {
        for (int i = 0; i < 3; i++) rpm[i] *= min_rpm / max_rpm;
    }

    // 速度指令
    for (int i = 0; i < 3; i++) motor[i].send("V%d\n", (int)rpm[i]);
}

// --------------------------------------------------------------------------
// Faulhaber::getSpeed(X速度, Y速度, 角速度)
// 車輪の速度を取得します
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Faulhaber::getSpeed(double &vx, double &vy, double &vr)
{
    int count = 0;
    static double v[3];
    static double last = muGetTickCount();
    static double last2 = muGetTickCount();

	//printf("motor = ");

	if (muGetTickCount() - last > 30) {
		// 各モータの回転数を取得
		for (int i = 0; i < 3; i++) {
			if (motor[i].send("GN\n")) {
				char buf[32];
				if (motor[i].recv(buf, 32) > 0) {
					int val;
					sscanf(buf, "%d\r\n", &val);

					//printf("%d ", val);

					// エラーチェック
					if (abs(val) <= maxSpeed[i]) {
						// サーボが入ってから一定時間経過後
						if (muGetTickCount() - last2 > 500) v[i] = (double)val * RPM_TO_V / (double)gearRatio[i];
						count++;
					}
				}
			}
		}

		//printf("                                     \n");

		// 回転速度の取得に成功
		if (count > 0) {
			// 速度[m/s]を計算
            rx = WHEEL_RADIUS * (SQRT3 * v[0] - SQRT3 * v[1]) / 3.0;
            ry = WHEEL_RADIUS * (v[0] + v[1] - 2.0 * v[2]) / 3.0;
            rr = WHEEL_RADIUS * (v[0] + v[1] + v[2]) / WHEEL_LENGTH / 3.0;
            //rx = (WHEEL_RADIUS * (v[0] - v[1])) / SQRT3;
            //ry = (WHEEL_RADIUS * (v[0] + v[1] - 2.0 * v[2])) / 3.0;
			//rr = (WHEEL_RADIUS * v[2] + ry) / WHEEL_LENGTH;,
			servo = 1;
		}
		// 失敗
		else {
			// 初期化
			for (int i = 0; i < 3; i++) v[i] = 0.0;
			rx = ry = rr = 0.0;
			servo = 0;
			last2 = muGetTickCount();
		}

		last = muGetTickCount();
	}

    // 出力
    vx = rx;
    vy = ry;
    vr = rr;

    return servo;
}