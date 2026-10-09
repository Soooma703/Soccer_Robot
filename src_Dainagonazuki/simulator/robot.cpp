#include ".\simulator.h"

//-----------------------------------------------------------------------------
// Robot::Robot()
// コンストラクタです Robotクラスが生成される際に呼ばれます
//-----------------------------------------------------------------------------
Robot::Robot()
{
    available = 0;
}

//-----------------------------------------------------------------------------
// Robot::~Robot()
// デストラクタです Robotクラスが破棄される際に呼ばれます
//-----------------------------------------------------------------------------
Robot::~Robot()
{
}

//-----------------------------------------------------------------------------
// Robot::make(名前, ワールド, 位置)
// ロボットの作成
// 戻り値 なし
//-----------------------------------------------------------------------------
void Robot::make(const char *name, dtWorld &world, const dVector3 pos)
{
    dReal m = 1.0, r = 0.035;

    // 正面のパーツ
    base[0].box(world, m, ROBOT_BASE1[0], ROBOT_BASE1[1], ROBOT_BASE1[2]);
    base[0].setPosition(pos[0] + ROBOT_BASE1[0] / 2.0 + ROBOT_BASE1[1] / (2.0 * SQRT3), pos[1], pos[2] + ROBOT_BASE1[2] / 2.0);

    // 右のパーツ(長いやつ)
    base[1].box(world, m, ROBOT_BASE1[0], ROBOT_BASE1[1], ROBOT_BASE1[2]);
    base[1].setRatation(0, 0, M_PI/3.0);
    base[1].setPosition(pos[0] - ((ROBOT_BASE1[0] / 2.0) + ROBOT_BASE1[1] / (2.0 * SQRT3)) * sin(M_PI/6.0), pos[1] - ((ROBOT_BASE1[0] / 2.0) + ROBOT_BASE1[1] / (2.0 * SQRT3)) * cos(M_PI/6.0), pos[2] + ROBOT_BASE1[2] / 2.0);

    // 左のパーツ(長いやつ)
    base[2].box(world, m, ROBOT_BASE1[0], ROBOT_BASE1[1], ROBOT_BASE1[2]);
    base[2].setRatation(0, 0, -M_PI/3.0);
    base[2].setPosition(pos[0] - ((ROBOT_BASE1[0] / 2.0) + ROBOT_BASE1[1] / (2.0 * SQRT3)) * sin(M_PI/6.0), pos[1] + ((ROBOT_BASE1[0] / 2.0) + ROBOT_BASE1[1] / (2.0 * SQRT3)) * cos(M_PI/6.0), pos[2] + ROBOT_BASE1[2] / 2.0);

    // フィンガー右(外側)
    base[3].box(world, m, ROBOT_BASE2[0], ROBOT_BASE2[1], ROBOT_BASE2[2]);
    base[3].setRatation(0, 0, -M_PI/3.0);
    base[3].setPosition(pos[0] + (ROBOT_BASE1[1] / SQRT3) * sin(M_PI/6.0) + 0.1 * SQRT3 / 4.0, pos[1] - (ROBOT_BASE1[1] / 2.0 - 0.025), pos[2] + ROBOT_BASE2[2] / 2.0);

    // フィンガー左(外側)
    base[4].box(world, m, ROBOT_BASE2[0], ROBOT_BASE2[1], ROBOT_BASE2[2]);
    base[4].setRatation(0, 0, M_PI/3.0);
    base[4].setPosition(pos[0] + (ROBOT_BASE1[1] / SQRT3) * sin(M_PI/6.0) + 0.1 * SQRT3 / 4.0, pos[1] + (ROBOT_BASE1[1] / 2.0 - 0.025), pos[2] + ROBOT_BASE2[2] / 2.0);

    // 後ろのパーツ
    base[5].box(world, m, ROBOT_BASE3[0], ROBOT_BASE3[1], ROBOT_BASE3[2]);
    base[5].setPosition(pos[0] - (ROBOT_BASE1[1] * SQRT3) / 3.0, pos[1], pos[2] + ROBOT_BASE2[2] / 2.0);

    // フィンガー右(内側)
    base[6].box(world, m, ROBOT_BASE4[0], ROBOT_BASE4[1], ROBOT_BASE4[2]);
    base[6].setPosition(pos[0] + ROBOT_BASE4[0] / 2.0 + 0.18, pos[1] - (ROBOT_BASE4[1] / 2.0 + 0.125), pos[2] + ROBOT_BASE2[2] / 2.0);

    // フィンガー左(内側)
    base[7].box(world, m, ROBOT_BASE4[0], ROBOT_BASE4[1], ROBOT_BASE4[2]);
    base[7].setPosition(pos[0] + ROBOT_BASE4[0] / 2.0 + 0.18, pos[1] + (ROBOT_BASE4[1] / 2.0 + 0.125), pos[2] + ROBOT_BASE2[2] / 2.0);

    // 右ホイール
    wheel[0].sphere(world, m, r);
    wheel[0].setRatation(M_PI/2.0, 0.0, M_PI/6.0);
    wheel[0].setPosition(pos[0] + (ROBOT_BASE1[1] / SQRT3) * sin(M_PI/6.0), pos[1] - ROBOT_BASE1[1] / 2.0, pos[2] - r - 0.005);

    // 左ホイール
    wheel[1].sphere(world, m, r);
    wheel[1].setRatation(-M_PI/2.0, 0.0, -M_PI/6.0);
    wheel[1].setPosition(pos[0] + (ROBOT_BASE1[1] / SQRT3) * sin(M_PI/6.0), pos[1] + ROBOT_BASE1[1] / 2.0, pos[2] - r - 0.005);

    // 後ホイール
    wheel[2].sphere(world, m, r);
    wheel[2].setRatation(0.0, -M_PI/2.0, 0.0);
    wheel[2].setPosition(pos[0] - (ROBOT_BASE1[1] / SQRT3), pos[1], pos[2] - r - 0.005);

    // コア
    core[0].box(world, m, ROBOT_CORE[0], ROBOT_CORE[1], ROBOT_CORE[2]);
    core[0].setPosition(pos[0], pos[1], pos[2] + ROBOT_CORE[2] / 2.0);

    // 右フレーム
    frame[0].box(world, m, ROBOT_FRAME[0], ROBOT_FRAME[1], ROBOT_FRAME[2]);
    frame[0].setRatation(0.0, -M_PI/6.0, -M_PI/3.0);
    frame[0].setPosition(pos[0] + 0.075, pos[1] - 0.13, pos[2] + ROBOT_BASE4[2] / 2.0 + 0.2325);

    // 左フレーム
    frame[1].box(world, m, ROBOT_FRAME[0], ROBOT_FRAME[1], ROBOT_FRAME[2]);
    frame[1].setRatation(0.0, -M_PI/6.0, M_PI/3.0);
    frame[1].setPosition(pos[0] + 0.075, pos[1] + 0.13, pos[2] + ROBOT_BASE4[2] / 2.0 + 0.2325);

    // 後ろフレーム
    frame[2].box(world, m, ROBOT_FRAME[0], ROBOT_FRAME[1], ROBOT_FRAME[2]);
    frame[2].setRatation(0.0, M_PI/6.0, 0.0);
    frame[2].setPosition(pos[0] - ROBOT_BASE1[1] / 3.0, pos[1], pos[2] + ROBOT_BASE4[2] / 2.0 + 0.2325);

    // ヘッド
    head[0].cylinder(world, m, 0.08, 0.15);
    head[0].setPosition(pos[0], pos[1], pos[2] + 0.47);

    // 土台をジョイントで繋ぐ
    base_joint[ 0].fixed(world, base[0], base[1]);
    base_joint[ 1].fixed(world, base[1], base[2]);
    base_joint[ 2].fixed(world, base[2], base[0]);
    base_joint[ 3].fixed(world, base[3], base[0]);
    base_joint[ 4].fixed(world, base[3], base[1]);
    base_joint[ 5].fixed(world, base[4], base[0]);
    base_joint[ 6].fixed(world, base[4], base[2]);
    base_joint[ 7].fixed(world, base[5], base[1]);
    base_joint[ 8].fixed(world, base[5], base[2]);
    base_joint[ 9].fixed(world, base[6], base[0]);
    base_joint[10].fixed(world, base[6], base[3]);
    base_joint[11].fixed(world, base[7], base[0]);
    base_joint[12].fixed(world, base[7], base[4]);

    // ホイールをジョイントで繋ぐ
    wheel_joint[0].hinge(world, wheel[0], base[3]);
    wheel_joint[1].hinge(world, wheel[1], base[4]);
    wheel_joint[2].hinge(world, wheel[2], base[5]);
    wheel_joint[0].setAxis(-1,  SQRT3, 0);
    wheel_joint[1].setAxis(-1, -SQRT3, 0);
    wheel_joint[2].setAxis( 1,      0, 0);
    wheel_joint[0].setAnchor(pos[0] + (ROBOT_BASE1[1]/SQRT3) * sin(M_PI/6.0), pos[1] - ROBOT_BASE1[1]/2.0, pos[2] - r - 0.005);
    wheel_joint[1].setAnchor(pos[0] + (ROBOT_BASE1[1]/SQRT3) * sin(M_PI/6.0), pos[1] + ROBOT_BASE1[1]/2.0, pos[2] - r - 0.005);
    wheel_joint[2].setAnchor(pos[0] - (ROBOT_BASE1[1]*SQRT3) / 3.0,           pos[1],                      pos[2] - r - 0.005);

    // コアをジョイントで繋ぐ
    core_joint[0].fixed(world, core[0], base[0]);
    core_joint[1].fixed(world, core[0], base[1]);
    core_joint[2].fixed(world, core[0], base[2]);

    // フレームをジョイントで繋ぐ
    frame_joint[ 0].fixed(world, frame[0], base[0]);
    frame_joint[ 1].fixed(world, frame[0], base[1]);
    frame_joint[ 2].fixed(world, frame[0], base[3]);
    frame_joint[ 3].fixed(world, frame[0], core[0]);
    frame_joint[ 4].fixed(world, frame[0], frame[1]);
    frame_joint[ 5].fixed(world, frame[1], base[0]);
    frame_joint[ 6].fixed(world, frame[1], base[2]);
    frame_joint[ 7].fixed(world, frame[1], base[4]);
    frame_joint[ 8].fixed(world, frame[1], core[0]);
    frame_joint[ 9].fixed(world, frame[1], frame[2]);
    frame_joint[10].fixed(world, frame[2], base[1]);
    frame_joint[11].fixed(world, frame[2], base[2]);
    frame_joint[12].fixed(world, frame[2], base[5]);
    frame_joint[13].fixed(world, frame[2], core[0]);
    frame_joint[14].fixed(world, frame[2], frame[0]);
    
    // ヘッドをジョイントで繋ぐ
    head_joint[0].fixed(world, head[0], frame[0]);
    head_joint[1].fixed(world, head[0], frame[1]);
    head_joint[2].fixed(world, head[0], frame[2]);

    // プロセスを開始
    process.create("player.exe", "-simulator", name, sizeof(Data));

    // SE読み込み
    se_shoot = dsLoadSound(FILE_SHOOT_SOUND);
    se_pass = dsLoadSound(FILE_PASS_SOUND);
    se_destroy = dsLoadSound(FILE_DESTROY_SOUND);

    // 利用可能に変更
    available = 1;
}

//-----------------------------------------------------------------------------
// Robot::draw(引数なし)
// 描画
// 戻り値 なし
//-----------------------------------------------------------------------------
void Robot::draw(void) 
{
    float xyz[3], hpr[3];
    dsGetViewpoint(xyz, hpr);

    // 共有メモリを開く
    Data *data = (Data*)MapViewOfFile(process, FILE_MAP_ALL_ACCESS, 0, 0, 0);
    if (data) {
        // ロール
        int x, y, z;
        dsProject(dBodyGetPosition(head[0]), &x, &y, &z);
        if (z <= 0) {
            // 番号
			char name[16];
			sprintf(name, "[%d]", data->id);
            if (data->role == Role::Alpha)  strcat(name, "ALPHA");
            if (data->role == Role::Beta)   strcat(name, "BETA");
            if (data->role == Role::Gamma)  strcat(name, "GAMMA");
            if (data->role == Role::Delta)  strcat(name, "DELTA");
            if (data->role == Role::Goalie) strcat(name, "GOALIE");
            dsSetColor(0.0, 0.5, 1.0);
            dsDrawText(x, y, name);
        }
    }

    // ロボット本体
    dsSetColor(0.1, 0.1, 0.1);
    for (int i = 0; i < BASE_PARTS_NUM; i++) base[i].draw();    
    for (int i = 0; i < CORE_PARTS_NUM; i++) core[i].draw();
    for (int i = 0; i < FRAME_PARTS_NUM; i++) frame[i].draw();

    // ゴーリー
    if (data) {
        if (data->role == Role::Goalie) dsDrawBox(dBodyGetPosition(core[0]), dBodyGetRotation(core[0]), ROBOT_GOALIE);
    }

    // ヘッド
    if (data) {
        if (xyz[2] > 3.0) {
            if (data->role == Role::Alpha) dsSetColor(1.0, 0.1, 0.1);
            if (data->role == Role::Beta)  dsSetColor(0.1, 0.1, 0.5);
            if (data->role == Role::Gamma) dsSetColor(1.0, 1.0, 0.1);
            if (data->role == Role::Delta) dsSetColor(1.0, 1.0, 1.0);
        }
    }
    for (int i = 0; i < HEAD_PARTS_NUM; i++) head[i].draw();

    // ホイール
    if (xyz[2] < 3.0) {
        dsSetColor(0.9, 0.9, 0.9);
        for (int i = 0; i < WHEEL_PARTS_NUM; i++) {
            if ((dBodyID)wheel[i]) {
                dReal radius = dGeomSphereGetRadius(wheel[i]);
                dsDrawCylinder(dGeomGetPosition(wheel[i]), dGeomGetRotation(wheel[i]), 0.024, radius);
            }
        }
    }

    // 共有メモリ閉じる
    if (data) UnmapViewOfFile(data);
}

//-----------------------------------------------------------------------------
// Robot::destroy(引数なし)
// 破棄
// 戻り値 なし
//-----------------------------------------------------------------------------
void Robot::destroy(void)
{
    // さようならジョイント
    for (int i = 0; i < BASE_JOINT_NUM; i++) base_joint[i].destroy();
    for (int i = 0; i < WHEEL_JOINT_NUM; i++) wheel_joint[i].destroy();
    for (int i = 0; i < CORE_JOINT_NUM; i++) core_joint[i].destroy();
    for (int i = 0; i < FRAME_JOINT_NUM; i++) frame_joint[i].destroy();
    for (int i = 0; i < HEAD_JOINT_NUM; i++) head_joint[i].destroy();

    // さようならボディ
    for (int i = 0; i < BASE_PARTS_NUM; i++) base[i].destroy();
    for (int i = 0; i < WHEEL_PARTS_NUM; i++) wheel[i].destroy();
    for (int i = 0; i < CORE_PARTS_NUM; i++) core[i].destroy();
    for (int i = 0; i < FRAME_PARTS_NUM; i++) frame[i].destroy();
    for (int i = 0; i < HEAD_PARTS_NUM; i++) head[i].destroy();

    // プロセスを終了
    process.destroy();

    // SE解放
    dsReleaseSound(se_shoot);
    dsReleaseSound(se_pass);
    dsReleaseSound(se_destroy);

    // 利用不可に変更
    available = 0;
}

//-----------------------------------------------------------------------------
// Robot::explode(引数なし)
// 破棄
// 戻り値 なし
//-----------------------------------------------------------------------------
void Robot::explode(void)
{
    // さようならジョイント
    for (int i = 0; i < BASE_JOINT_NUM; i++) base_joint[i].destroy();
    for (int i = 0; i < WHEEL_JOINT_NUM; i++) wheel_joint[i].destroy();
    for (int i = 0; i < CORE_JOINT_NUM; i++) core_joint[i].destroy();
    for (int i = 0; i < FRAME_JOINT_NUM; i++) frame_joint[i].destroy();
    for (int i = 0; i < HEAD_JOINT_NUM; i++) head_joint[i].destroy();

    // ボディを吹き飛ばす
	for (int i = 0; i < BASE_PARTS_NUM; i++) dBodySetLinearVel(base[i], (dReal)muRandRange(-5, 5), (dReal)muRandRange(-5, 5), (dReal)muRandRange(0, 5));
	for (int i = 0; i < WHEEL_PARTS_NUM; i++) dBodySetLinearVel(wheel[i], (dReal)muRandRange(-5, 5), (dReal)muRandRange(-5, 5), (dReal)muRandRange(0, 5));
	for (int i = 0; i < CORE_PARTS_NUM; i++) dBodySetLinearVel(core[i], (dReal)muRandRange(-5, 5), (dReal)muRandRange(-5, 5), (dReal)muRandRange(0, 5));
	for (int i = 0; i < FRAME_PARTS_NUM; i++) dBodySetLinearVel(frame[i], (dReal)muRandRange(-5, 5), (dReal)muRandRange(-5, 5), (dReal)muRandRange(0, 5));
	for (int i = 0; i < HEAD_PARTS_NUM; i++) dBodySetLinearVel(head[i], (dReal)muRandRange(-5, 5), (dReal)muRandRange(-5, 5), (dReal)muRandRange(0, 5));

    // 爆発音
    dsPlaySound(se_destroy);

    // プロセスを終了
    process.destroy();

    // 利用不可に変更
    available = 0;
}

// --------------------------------------------------------------------------
// Robot::setSpeed(X速度, Y速度, 角速度)
// 車輪の速度を設定します
// 戻り値 なし
// --------------------------------------------------------------------------
void Robot::setSpeed(double vx, double vy, double vr)
{
    double v[3] = {0.0};
    const double wr = 0.035, wl = 0.2;
    v[0] = ( SQRT3 * vx * 0.5 + vy * 0.5 + wl * vr) / wr;
    v[1] = (-SQRT3 * vx * 0.5 + vy * 0.5 + wl * vr) / wr;
    v[2] = (                         -vy + wl * vr) / wr;
    for (int i = 0; i < 3; i++) {
        if ((dJointID)wheel_joint[i]) {
            dJointSetHingeParam(wheel_joint[i], dParamFMax, 5.0);
            //double vel = 0.5 * dJointGetHingeParam(wheel_joint[i], dParamVel);
            //const double kp = 20.0, kd = 25.0;
            //double sub = v[i] * 2.0 - vel
            //double u = kp * (sub + kd * (sub)
            dJointSetHingeParam(wheel_joint[i], dParamVel, v[i] * 2.0);
        }
    }
}

// --------------------------------------------------------------------------
// Robot::getSpeed(X速度, Y速度, 角速度)
// 車輪の速度を取得します
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
void Robot::getSpeed(double &vx, double &vy, double &vr)
{
    double v[3] = {0.0};
    const double wr = 0.035, wl = 0.2;
    for (int i = 0; i < 3; i++) {
        if ((dJointID)wheel_joint[i]) v[i] = 0.5 * dJointGetHingeParam(wheel_joint[i], dParamVel);
    }
    vy = (wr * (v[0] + v[1] - 2.0 * v[2])) / 3.0;
    vx = (wr * (v[0] - v[1])) / SQRT3;
    vr = (wr * v[2] + vy) / wl;
}

//-----------------------------------------------------------------------------
// Robot::kick(ボール, キック力, オプション)
// ボールを蹴る
// 戻り値 なし
//-----------------------------------------------------------------------------
void Robot::kick(dtObject &ball, int power, int option)
{
	static int kickcount = 0;
	if (kickcount < 100){
		kickcount++;//バグ防止
	}

    if (available) {
        const double vel = 5.5;
        const dReal *robot_xyz = dBodyGetPosition(base[0]);
        const dReal *robot_hpr = dBodyGetRotation(base[0]);
        const dReal *ball_xyz = dBodyGetPosition(ball);
        double distance = sqrt(pow2(robot_xyz[0] - ball_xyz[0]) + pow2(robot_xyz[1] - ball_xyz[1])+ pow2(robot_xyz[2] - ball_xyz[2]));
        double angle = muAngle(robot_xyz[0], robot_xyz[1], ball_xyz[0], ball_xyz[1], atan2(robot_hpr[4], robot_hpr[0]));
        // ボールを持っている
        if (distance < 0.3 && fabs(angle) < M_PI/6.0) {
            // 最大値制限
            if (power > KICKER_MAX_POWER) power = KICKER_MAX_POWER;
            if (power < 0) power = 0;

            // キック優先
            if (power > 0) {
                // キック力に応じて指令を変更
                if (power >= KICKER_MAX_POWER) {
                    dBodySetLinearVel(ball, 1.0 * vel * robot_hpr[0], 1.0 * vel * robot_hpr[4], 1.0 * vel);
                    dsPlaySound(se_shoot);
                }
                else if (power >= KICKER_HIGH_POWER) {
                    dBodySetLinearVel(ball, 0.9 * vel * robot_hpr[0], 0.9 * vel * robot_hpr[4], 0.9 * vel);
                    dsPlaySound(se_shoot);
                }
                else if (power >= KICKER_MID_POWER) {
                    dBodySetLinearVel(ball, 0.8 * vel * robot_hpr[0], 0.8 * vel * robot_hpr[4], 0.5 * vel);
                    dsPlaySound(se_shoot);
                }
                else if (power >= KICKER_LOW_POWER) {
                    dBodySetLinearVel(ball, 0.7 * vel * robot_hpr[0], 0.7 * vel * robot_hpr[4], 0.0 * vel);
                    dsPlaySound(se_pass);
                }
                else if (power >= KICKER_MIN_POWER) {
                    dBodySetLinearVel(ball, 0.25/*0.5*/ * vel * robot_hpr[0], 0.5 * vel * robot_hpr[4], 0.0 * vel);
                    dsPlaySound(se_pass);
                }

				kickcount = 0;		//kick後は保持しないためのカウント
            }
			if (kickcount > 20){
				// ボール保持機構（吸い込む）
				dBodySetLinearVel(ball, -(distance - 0.17) * 30.0 * robot_hpr[0], -(distance - 0.17) * 30.0 * robot_hpr[4], 0.0);
			}
        }
    }
}