#include ".\simulator.h"

//-----------------------------------------------------------------------------
// view(ロボット, 敵ロボット, ボール)
// シミュレーション中のカメラ制御
// 戻り値 なし
//-----------------------------------------------------------------------------
void view(Robot robot[], Enemy enemy[], dtObject &ball)
{
    float xyz[3], hpr[3], cam_xyz[3], cam_hpr[3];
    const double cam_offset = 2.0;
    static double cam_angle = 180.0;

    // ボール位置
    const dReal *ball_xyz = dBodyGetPosition(ball);

    // プレイヤー選択
    double robot_xyz[3], robot_angle = 0.0, distance = 0.0;
    dBodyID playerID = getPlayerID(robot, enemy, ball);
    if (playerID == NULL) {
        for (int i = 0; i < 3; i++) robot_xyz[i] = ball_xyz[i];
    }
    else {
        const dReal *robot_pos = dBodyGetPosition(playerID);
        const dReal *robot_hpr = dBodyGetRotation(playerID);
        for (int i = 0; i < 3; i++) robot_xyz[i] = robot_pos[i];
        robot_angle = atan2(robot_hpr[4], robot_hpr[0]);
        distance = muDistance(robot_xyz[0], robot_xyz[1], ball_xyz[0], ball_xyz[1]);
    }

    // ループタイム計測
    static double last = dsGetTickCount();
    double time = dsGetTickCount() - last;
    if (time > 100) time = 100;
    last = dsGetTickCount();

    // キーボード操作
    static int mode = 0, camera = 1;
    if (muKeyPush('V')) mode ^= 1;
    if (muKeyPush(VK_SPACE)) camera ^= 1;
    if (dsGetKeyState('Q') && dsGetKeyState('W')) cam_angle = robot_angle * RAD_TO_DEG;
    else if (dsGetKeyState('Q')) cam_angle += time * 0.05;
    else if (dsGetKeyState('W')) cam_angle -= time * 0.05;

    // カメラの向きを-180～180に修正
    if (cam_angle >  180) cam_angle -= 360;
    if (cam_angle < -180) cam_angle += 360;

    // 現在の視点を取得
    dsGetViewpoint(cam_xyz, cam_hpr);

    // 目標点を設定
    if (camera) {
        switch (mode) {
            // 上空視点
            case 1:
                hpr[0] = cam_angle = 90;
                hpr[1] = -90;
                hpr[2] =   0;
                xyz[0] = (robot_xyz[0] + ball_xyz[0])/2.0 - (cam_offset + distance * 1.5) * cos(hpr[0] * DEG_TO_RAD) * cos(hpr[1] * DEG_TO_RAD);
                xyz[1] = (robot_xyz[1] + ball_xyz[1])/2.0 - (cam_offset + distance * 1.5) * sin(hpr[0] * DEG_TO_RAD) * cos(hpr[1] * DEG_TO_RAD);
                xyz[2] = 3.0 - (cam_offset + distance * 0.5) * sin(hpr[1] * DEG_TO_RAD);
                break;

            // 通常視点
            default:
                // ボールが近いとき
                if (distance < 7.0) {
                    cam_angle += 0.02 * muAngle((double)cam_xyz[0], (double)cam_xyz[1], ball_xyz[0], ball_xyz[1], (double)cam_hpr[0] * DEG_TO_RAD) * RAD_TO_DEG;
                    hpr[0] = cam_hpr[0] + time*0.03 * muLimit2PI(cam_angle * DEG_TO_RAD - cam_hpr[0] * DEG_TO_RAD) * RAD_TO_DEG;
                    hpr[1] = -20.0;
                    hpr[2] =   0.0;
                    xyz[0] = (1.5*robot_xyz[0] + 0.5*ball_xyz[0])/2.0 - (cam_offset + distance * 0.1) * cos(hpr[0] * DEG_TO_RAD) * cos(hpr[1] * DEG_TO_RAD);
                    xyz[1] = (1.5*robot_xyz[1] + 0.5*ball_xyz[1])/2.0 - (cam_offset + distance * 0.1) * sin(hpr[0] * DEG_TO_RAD) * cos(hpr[1] * DEG_TO_RAD);
                    xyz[2] = 1.0;
                }
                // ボールが遠いとき
                else {
                    cam_angle += 0.02 * muAngle((double)cam_xyz[0], (double)cam_xyz[1], robot_xyz[0], robot_xyz[1], (double)cam_hpr[0] * DEG_TO_RAD) * RAD_TO_DEG;
                    hpr[0] = cam_hpr[0] + time*0.03 * muLimit2PI(cam_angle*DEG_TO_RAD - cam_hpr[0]*DEG_TO_RAD)*RAD_TO_DEG;
                    hpr[1] = -20.0;
                    hpr[2] =   0.0;
                    xyz[0] = robot_xyz[0] - cam_offset * cos(hpr[0] * DEG_TO_RAD) * cos(hpr[1] * DEG_TO_RAD);
                    xyz[1] = robot_xyz[1] - cam_offset * sin(hpr[0] * DEG_TO_RAD) * cos(hpr[1] * DEG_TO_RAD);
                    xyz[2] = 1.0;
                }
                break;
        }

        // カメラの位置と向きをP制御で調整
        for (int i = 0; i < 3; i++) {
            const double k = time * 0.002;
            cam_hpr[i] = cam_hpr[i] + k * (hpr[i] - cam_hpr[i]);
            cam_xyz[i] = cam_xyz[i] + k * (xyz[i] - cam_xyz[i]);
        }

        // カメラの位置と角度をセット
        dsSetViewpoint(cam_xyz, cam_hpr);
    }
}