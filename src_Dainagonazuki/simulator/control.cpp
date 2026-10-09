#include ".\simulator.h"

//-----------------------------------------------------------------------------
// controlRobot(ロボット, 敵ロボット, ボール)
// ロボットの制御
// 戻り値 プレイヤー番号
//-----------------------------------------------------------------------------
void control(Robot robot[], Enemy enemy[], dtObject &ball)
{
    // ループタイム計測
    static double last = dsGetTickCount();
    double time = dsGetTickCount() - last;
    last = dsGetTickCount();

    // プレイヤー番号
    dBodyID playerID = getPlayerID(robot, enemy, ball);

    // 味方ロボットの制御
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        // 共有メモリを開く
        Data *data = (Data*)MapViewOfFile(robot[i], FILE_MAP_ALL_ACCESS, 0, 0, 0);
        if (data) {
            // 車輪を動かす
            double v[3] = {0.0};
            if ((dBodyID)robot[i] == playerID && (dsGetKeyState(DS_UP) || dsGetKeyState(DS_DOWN) || dsGetKeyState(DS_LEFT) || dsGetKeyState(DS_RIGHT))) {
                if (dsGetKeyState(DS_UP))    v[0] =  1.0;
                if (dsGetKeyState(DS_DOWN))  v[0] = -1.0;
                if (dsGetKeyState(DS_LEFT))  v[2] =  1.0;
                if (dsGetKeyState(DS_RIGHT)) v[2] = -1.0;
            }
            else {
                v[0] = data->hardware.motors.command.vx;
                v[1] = data->hardware.motors.command.vy;
                v[2] = data->hardware.motors.command.vr;
            }
            robot[i].setSpeed(v[0], v[1], v[2]);

            // キッカー
            if (dsGetKeyState('Z')) data->hardware.kicker.power = KICKER_MAX_POWER;
            if (dsGetKeyState('X')) data->hardware.kicker.power = KICKER_LOW_POWER;
            if (data->hardware.kicker.power > 0) {
                static double kickerTime[MAX_ROBOT_NUM];
                if (muGetTickCount() - kickerTime[i] < KICKER_WAIT_TIME) data->hardware.kicker.power = 0;
                else kickerTime[i] = muGetTickCount();
            }
            robot[i].kick(ball, data->hardware.kicker.power, data->hardware.kicker.option);

            // 共有メモリを閉じる
            UnmapViewOfFile(data);
        }
    }

    // 敵ロボットの制御
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        // 共有メモリを開く
        Data *data = (Data*)MapViewOfFile(enemy[i], FILE_MAP_ALL_ACCESS, 0, 0, 0);
        if (data) {
            // 車輪を動かす
            double v[3] = {0.0};
            if ((dBodyID)enemy[i] == playerID && (dsGetKeyState(DS_UP) || dsGetKeyState(DS_DOWN) || dsGetKeyState(DS_LEFT) || dsGetKeyState(DS_RIGHT))) {
                if (dsGetKeyState(DS_UP))    v[0] =  1.0;
                if (dsGetKeyState(DS_DOWN))  v[0] = -1.0;
                if (dsGetKeyState(DS_LEFT))  v[2] =  1.0;
                if (dsGetKeyState(DS_RIGHT)) v[2] = -1.0;
            }
            else {
                v[0] = data->hardware.motors.command.vx;
                v[1] = data->hardware.motors.command.vy;
                v[2] = data->hardware.motors.command.vr;
            }
            enemy[i].setSpeed(v[0], v[1], v[2]);

            // キッカー
            if (dsGetKeyState('Z')) data->hardware.kicker.power = KICKER_MAX_POWER;
            if (dsGetKeyState('X')) data->hardware.kicker.power = KICKER_MIN_POWER;
            if (data->hardware.kicker.power > 0) {
                static double kickerTime[MAX_ROBOT_NUM];
                if (muGetTickCount() - kickerTime[i] < KICKER_WAIT_TIME) data->hardware.kicker.power = 0;
                else kickerTime[i] = muGetTickCount();
            }
            enemy[i].kick(ball, data->hardware.kicker.power, data->hardware.kicker.option);

            // 共有メモリを閉じる
            UnmapViewOfFile(data);
        }
    }

    // ボール減速
    double vel[3];
    const dReal *ball_vel = dBodyGetLinearVel(ball);
    const dReal *ball_xyz = dBodyGetPosition(ball);
    for(int i = 0; i < 3; i++) vel[i] = ball_vel[i] - 1.0 * time * 0.001 * ball_vel[i];
    if (ball_xyz[2] < 0.3) dBodySetLinearVel(ball, vel[0], vel[1], ball_vel[2]);

    // 自爆
    static double last_destroy;
    if (dsGetKeyState('D')) {
        if (muGetTickCount() - last_destroy > 1000) {
            for (int i = 0; i < MAX_ROBOT_NUM; i++) {
                if (robot[i].available) {
                    if ((dBodyID)robot[i] == playerID) {
                        robot[i].explode();
                        last_destroy = muGetTickCount();
                    }
                }
                if (enemy[i].available) {
                    if ((dBodyID)enemy[i] == playerID) {
                        enemy[i].explode();
                        last_destroy = muGetTickCount();
                    }
                }
            }
        }
    }
}

//-----------------------------------------------------------------------------
// getPlayerID(ロボット, 敵ロボット, ボール)
// ロボットの制御
// 戻り値 プレイヤー番号
//-----------------------------------------------------------------------------
dBodyID getPlayerID(Robot robot[], Enemy enemy[], dtObject &ball)
{
    dBodyID playerID = NULL;

    // ボールに一番近いロボット
    double distance = 100.0;
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        const dReal *ball_pos = dBodyGetPosition(ball);

        // ロボット
        if (robot[i].available) {
            const dReal *robot_pos = dBodyGetPosition(robot[i]);
            double dist = muDistance(robot_pos[0], robot_pos[1], ball_pos[0], ball_pos[1]);
            if (dist < 7.0 && dist < distance) {
                distance = dist;
                playerID = (dBodyID)robot[i];
            }
        }

        // 敵ロボット
        if (enemy[i].available) {
            const dReal *enemy_pos = dBodyGetPosition(enemy[i]);
            double dist = muDistance(enemy_pos[0], enemy_pos[1], ball_pos[0], ball_pos[1]);
            if (dist < 7.0 && dist < distance) {
                distance = dist;
                playerID = (dBodyID)enemy[i];
            }
        }
    }

    // プレイヤー切り替え
    static double time;
    static dBodyID lastID = NULL;
    if (playerID != lastID) {
        if (distance == 100.0) time = muGetTickCount();
        if (muGetTickCount() - time > 500) lastID = playerID;
        else playerID = lastID;
    }
    else time = muGetTickCount();

    return playerID;
}