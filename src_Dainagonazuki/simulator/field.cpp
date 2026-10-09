#include ".\simulator.h"

//ゴール部品
// 0:right panel, 1:left panel, 2:back panel, 3;bar,
// 4: right wall paper, 5: left wall paper, 6: back wall paper
const dReal GOAL_SIDES[7][3] = {{0.635, 0.125, 1.000}, 
                                {0.635, 0.125, 1.000}, {0.125, 2.010, 1.00}, {0.125, 2.270, 0.125},
                                {0.500, 0.010, 1.000}, {0.500, 0.010, 1.00}, {0.010, 2.010, 1.000}};

//-----------------------------------------------------------------------------
// Field::Field()
// コンストラクタです Fieldクラスが生成される際に呼ばれます
//-----------------------------------------------------------------------------
Field::Field()
{
}

//-----------------------------------------------------------------------------
// Field::~Field()
// デストラクタです Fieldクラスが破棄される際に呼ばれます
//-----------------------------------------------------------------------------
Field::~Field()
{
}

//-----------------------------------------------------------------------------
// drawCircle(半径, 中心点, 開始角度, 終端角度) 
// 円の描画
// 戻り値 なし
//-----------------------------------------------------------------------------
static void drawCircle(dReal r, dReal center[2], int start, int end)
{
    dReal pos1[3], pos2[3], z = 0.02;
    pos1[0] = r * cos(start * DEG_TO_RAD) + center[0];  
    pos1[1] = r * sin(start * DEG_TO_RAD) + center[1];  
    pos1[2] = z;
    for (int i = start; i <= end; i++) {
        pos2[0] = r* cos(i * M_PI/180.0) + center[0];
        pos2[1] = r* sin(i * M_PI/180.0) + center[1];
        pos2[2] = z;
        dsDrawLine(pos1, pos2);
        pos1[0] = pos2[0]; pos1[1] = pos2[1]; pos1[2] = pos2[2];
    }
}

//-----------------------------------------------------------------------------
// Field::make(ワールド)
// フィールドの作成
// 戻り値 なし
//-----------------------------------------------------------------------------
void Field::make(dtWorld &world)
{
    dMatrix3 q1, q2;
    dRFromAxisAndAngle(q1, 0, 0, 1, -M_PI/4);
    dRFromAxisAndAngle(q2, 0, 0, 1,  M_PI/4);

    // エンドの壁
    for (int i = 0; i <= 1; i++) wall[i] = dCreateBox(world, 0.05, 13.0, 10.0);
    dGeomSetPosition(wall[0],  11.0, 0, 5.01);
    dGeomSetPosition(wall[1], -11.0, 0, 5.01);

    // サイドの壁
    for (int i = 2; i <= 3; i++) wall[i] = dCreateBox(world, 21.0, 0.05, 10.0);
    dGeomSetPosition(wall[2], 0, -7.0, 5.01);
    dGeomSetPosition(wall[3], 0,  7.0, 5.01);
    
    // 見えない壁
    for (int i = 4; i < 6; i++) wall[i] = dCreateBox(world, 0.6, 0.05, 10.0);
    dGeomSetRotation(wall[4], q1);
    dGeomSetPosition(wall[4], 10.75,  6.75, 5.01);
    dGeomSetRotation(wall[5], q2);
    dGeomSetPosition(wall[5], 10.75, -6.75, 5.01);

    // 見えない壁
    for (int i = 6; i < 8; i++) wall[i] = dCreateBox(world, 0.6, 0.05, 10.0);
    dGeomSetRotation(wall[6], q1);
    dGeomSetPosition(wall[6], -10.75, -6.75, 5.01);
    dGeomSetRotation(wall[7], q2);
    dGeomSetPosition(wall[7], -10.75,  6.75, 5.01);

    // ゴール
    dReal pos[7][3] = {{-9.3180, 1.0800, 0.5050}, {-9.3180, -1.0800, 0.5050}, {-9.5900,  0.0000, 0.5050}, {-9.0625, 0.0000, 1.0700}, {-9.2500,  1.0050, 0.5050}, {-9.2500, -1.0050, 0.5050}, {-9.5055, 0.0000, 0.5050}};
    dReal pos2[7][3] = {{9.3180, 1.0800, 0.5050}, {9.3180, -1.0800, 0.5050}, {9.5900,  0.0000, 0.5050}, {9.0625, 0.0000, 1.0700}, {9.2500,  1.0050, 0.5050}, {9.2500, -1.0050, 0.5050}, {9.5055, 0.0000, 0.5050}};

    // 部品いろいろ
    for (int i = 0; i < 7; i++) {
        goal[i] = dCreateBox(world, GOAL_SIDES[i][0], GOAL_SIDES[i][1], GOAL_SIDES[i][2]);
        goal2[i] = dCreateBox(world, GOAL_SIDES[i][0], GOAL_SIDES[i][1], GOAL_SIDES[i][2]);
        dGeomSetPosition(goal[i], pos[i][0], pos[i][1], pos[i][2]);
        dGeomSetPosition(goal2[i], pos2[i][0], pos2[i][1], pos2[i][2]);
    }
}

//-----------------------------------------------------------------------------
// Field::destroy(引数なし)
// 破棄
// 戻り値 なし
//-----------------------------------------------------------------------------
void Field::destroy()
{
    for (int i = 0; i < 8; i++) wall[i].destroy();
    for (int i = 0; i < 7; i++) goal[i].destroy();
    for (int i = 0; i < 7; i++) goal2[i].destroy();
}

//-----------------------------------------------------------------------------
// Field::draw(ロボット, 敵ロボット, ボール)
// 描画
// 戻り値 なし
//-----------------------------------------------------------------------------
void Field::draw(Robot robot[], Enemy enemy[], dtObject &ball) 
{
    // 壁の描画
    dReal wall1[3] = {0.05, 14.0, 0.1};
    dReal wall2[3] = {22.0, 0.05, 0.1};
    dReal wallPos[4][3] = {{11.0, 0.0, 0.05}, {-11.0, 0.0, 0.05}, {0.0, -7.0, 0.05}, {0.0, 7.0, 0.05}};
    dsSetColor(0.0, 0.0, 0.0);
    dsDrawBox(wallPos[0], dGeomGetRotation(wall[0]), wall1);
    dsDrawBox(wallPos[1], dGeomGetRotation(wall[1]), wall1);
    dsDrawBox(wallPos[2], dGeomGetRotation(wall[2]), wall2);
    dsDrawBox(wallPos[3], dGeomGetRotation(wall[3]), wall2);

    // 白線描画
    dReal z = 0.02;
    dReal center_r = 2.0, corner_r = 0.75;
    dReal pos[][3] = {{9.0, 6.0, z}, {9.0, -6.0, z}, {-9.0, -6.0, z}, {-9.0, 6.0, z}, {0.0, 6.0, z}, {0.0, -6.0, z}, {9.0, 1.9, z}, {8.25, 1.9, z}, {8.25, -1.9, z}, {9.0, -1.9, z}, {-9.0, 1.9, z}, {-8.25, 1.9, z}, {-8.25,-1.9, z}, {-9.0,-1.9, z}, {9.0, 3.25, z}, {6.75, 3.25, z}, {6.75, -3.25, z}, {9.0, -3.25, z}, {-9.0, 3.25, z}, {-6.75, 3.25, z}, {-6.75, -3.25, z}, {-9.0, -3.25, z}};
    dsSetColor(1.3, 1.3, 1.3);
    dsDrawLine(pos[0], pos[1]);   dsDrawLine(pos[1], pos[2]);   dsDrawLine(pos[2], pos[3]);
    dsDrawLine(pos[3], pos[0]);   dsDrawLine(pos[4], pos[5]);
    dsDrawLine(pos[6], pos[7]);   dsDrawLine(pos[7],  pos[8]);  dsDrawLine(pos[8],  pos[9]);
    dsDrawLine(pos[10], pos[11]); dsDrawLine(pos[11], pos[12]); dsDrawLine(pos[12], pos[13]);
    dsDrawLine(pos[14], pos[15]); dsDrawLine(pos[15], pos[16]); dsDrawLine(pos[16], pos[17]);
    dsDrawLine(pos[18], pos[19]); dsDrawLine(pos[19], pos[20]); dsDrawLine(pos[20], pos[21]);

    // センターサークル
    dReal pos_center[2] = {0, 0};
    dReal pos_corner[4][2] = {{-9.0, -6.0}, {-9.0, 6.0}, {9.0, 6.0}, {9.0, -6.0}};
    drawCircle(center_r, pos_center,       0,  360);
    drawCircle(corner_r, pos_corner[0],    0,   90);
    drawCircle(corner_r, pos_corner[1],  -90,    0);
    drawCircle(corner_r, pos_corner[3],   90,  180);
    drawCircle(corner_r, pos_corner[2], -180,  -90);

    // ゴール描画
    float xyz[3], hpr[3];
    float alpha = 1.0, alpha2 = 1.0;
    const dReal *ball_xyz  = dBodyGetPosition(ball);    // ボールの位置
    double goalPoint[31][2] =  {{-9.00, 1.10},{-9.10, 1.10},{-9.20, 1.10},{-9.30, 1.10},{-9.40, 1.10},{-9.550, 1.10},{-9.550, 0.90},{-9.550, 0.80},{-9.550, 0.70},{-9.550, 0.60},{-9.550, 0.50},{-9.550, 0.40},{-9.550, 0.30},{-9.550, 0.20},{-9.550, 0.10},{-9.550, 0.00},{-9.550, -0.10},{-9.550, -0.20},{-9.550, -0.30},{-9.550, -0.40},{-9.550, -0.50},{-9.550, -0.60},{-9.550, -0.70},{-9.550, -0.80},{-9.550, -0.90},{-9.550, -1.10},{-9.40, -1.10},{-9.30, -1.10},{-9.20, -1.10},{-9.10, -1.10},{-9.00, -1.10}};
    double goalPoint2[31][2] = {{9.00, 1.10},{9.10, 1.10},{9.20, 1.10},{9.30, 1.10},{9.40, 1.10},{9.550, 1.10},{9.550, 0.90},{9.550, 0.80},{9.550, 0.70},{9.550, 0.60},{9.550, 0.50},{9.550, 0.40},{9.550, 0.30},{9.550, 0.20},{9.550, 0.10},{9.550, 0.00},{9.550, -0.10},{9.550, -0.20},{9.550, -0.30},{9.550, -0.40},{9.550, -0.50},{9.550, -0.60},{9.550, -0.70},{9.550, -0.80},{9.550, -0.90},{9.550, -1.10},{9.40, -1.10},{9.30, -1.10},{9.20, -1.10},{9.10, -1.10},{9.00, -1.10}};

    // プレイヤー選択
    double robot_xyz[3];
    dBodyID playerID = getPlayerID(robot, enemy, ball);
    if (!playerID) {
        for (int i = 0; i < 3; i++) robot_xyz[i] = ball_xyz[i];
    }
    else {
        const dReal *robot_pos = dBodyGetPosition(playerID);
        for (int i = 0; i < 3; i++) robot_xyz[i] = robot_pos[i];
    }

    // 現在の視点を取得
    dsGetViewpoint(xyz, hpr);

    // 透明度を設定
    for (int i = 0; i < 31; i++) {
        double dist1 = muDistance(goalPoint[i][0], goalPoint[i][1], (double)xyz[0], (double)xyz[1]);
        double dist2 = muDistance(goalPoint2[i][0], goalPoint2[i][1], (double)xyz[0], (double)xyz[1]);
        double dist3 = muDistance(robot_xyz[0], robot_xyz[1], (double)xyz[0], (double)xyz[1]);
        double dist4 = muDistance(ball_xyz[0], ball_xyz[1], (double)xyz[0], (double)xyz[1]);
        double angle1 = muAngle((double)xyz[0], (double)xyz[1], goalPoint[i][0], goalPoint[i][1], hpr[0]*DEG_TO_RAD);
        double angle2 = muAngle((double)xyz[0], (double)xyz[1], goalPoint2[i][0], goalPoint2[i][1], hpr[0]*DEG_TO_RAD);
        double angle3 = muAngle((double)xyz[0], (double)xyz[1], robot_xyz[0], robot_xyz[1], hpr[0]*DEG_TO_RAD);
        double angle4 = muAngle((double)xyz[0], (double)xyz[1], ball_xyz[0], ball_xyz[1], hpr[0]*DEG_TO_RAD);
        if (xyz[2] < 2.0 && muAngleDifference(angle1, angle3) < 0.11/dist1 && dist1 < dist3) alpha = 0.5;
        if (xyz[2] < 2.0 && muAngleDifference(angle2, angle3) < 0.11/dist2 && dist2 < dist3) alpha2 = 0.5;
        if (xyz[2] < 2.0 && fabs(angle4) < 30*DEG_TO_RAD && muAngleDifference(angle1, angle4) < 0.1/dist1 && dist1 < dist4) alpha = 0.5;
        if (xyz[2] < 2.0 && fabs(angle4) < 30*DEG_TO_RAD && muAngleDifference(angle2, angle4) < 0.1/dist2 && dist2 < dist4) alpha2 = 0.5;
    }

    // 描画
    for (int i = 0; i < 7; i++) {
        if (i < 4)  dsSetColorAlpha(1.3f, 1.3f, 1.3f, alpha);
        else        dsSetColorAlpha(1.3f, 1.3f, 0.0f, alpha);
        goal[i].draw();
 
        if (i < 4)  dsSetColorAlpha(1.3f, 1.3f, 1.3f, alpha2);
        else        dsSetColorAlpha(0.0f, 0.0f, 2.0f, alpha2);
        goal2[i].draw();
    }
}