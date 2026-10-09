#include ".\simulator.h"

//-----------------------------------------------------------------------------
// drawMap(ロボット, 敵ロボット, ボール) 
// マップを描画する
// 戻り値 なし
//-----------------------------------------------------------------------------
void drawMap(Robot robot[], Enemy enemy[], dtObject &ball)
{
    static double alpha = 0.4;              // 透明度
    const double offsetX = 0.68;            // マップの位置(X座標)
    const double offsetY = -0.65;           // マップの位置(Y座標)

    // 透明度を設定
    alpha  += 0.01;
    if(alpha > 1.0) alpha = 1.0;

	// 変換行列を保存
	float view[4], model[16], proj[16];
	glGetFloatv(GL_VIEWPORT, view);
	glGetFloatv(GL_PROJECTION_MATRIX, proj);
	glGetFloatv(GL_MODELVIEW_MATRIX, model);

	// 3D→2D変換
	glMatrixMode(GL_PROJECTION);
	glLoadIdentity();
	glOrtho(0, view[2], view[3], 0, -1.0, 10000.0);
	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();

	// OpenGL設定
	//glDisable(GL_TEXTURE_2D);
	//glDisable(GL_LIGHTING);
	//glColor4f(color[0], color[1], color[2], color[3]);
	//glPushAttrib(GL_LIST_BIT);

    // OpenGL設定
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();

    // コート内（緑）
    glColor4f(0.35, 0.8, 0.35, 0.8*alpha);
    glBegin(GL_QUADS);
    glVertex2d(offsetX - 0.2835, offsetY - 0.295);
    glVertex2d(offsetX + 0.2835, offsetY - 0.295);
    glVertex2d(offsetX + 0.2835, offsetY + 0.295);
    glVertex2d(offsetX - 0.2835, offsetY + 0.295);
    glEnd();

    // コート外枠（黒）
    glColor4f(0.1, 0.1, 0.1, 0.3*alpha);
    glBegin(GL_LINE_LOOP);
    glVertex2d(offsetX - 0.2835, offsetY - 0.295);
    glVertex2d(offsetX + 0.2835, offsetY - 0.295);
    glVertex2d(offsetX + 0.2835, offsetY + 0.295);
    glVertex2d(offsetX - 0.2835, offsetY + 0.295);
    glEnd();

    // センターライン
    glColor4f(1, 1, 1 , 0.3*alpha);
    glBegin(GL_LINES);
    glVertex2d(offsetX, offsetY - 0.24);
    glVertex2d(offsetX, offsetY + 0.24);
    glEnd();

    // コート外枠（白）
    glBegin(GL_LINE_LOOP);
    glVertex2d(offsetX - 0.2268, offsetY - 0.24);
    glVertex2d(offsetX + 0.2268, offsetY - 0.24);
    glVertex2d(offsetX + 0.2268, offsetY + 0.24);
    glVertex2d(offsetX - 0.2268, offsetY + 0.24);
    glEnd();

    // 青ゴールペナルティエリア
    glBegin(GL_LINE_STRIP);
    glVertex2d(offsetX + 0.2268, offsetY - 0.135);
    glVertex2d(offsetX + 0.1675, offsetY - 0.135);
    glVertex2d(offsetX + 0.1675, offsetY + 0.125);
    glVertex2d(offsetX + 0.2268, offsetY + 0.125);
    glEnd();

    // 青ゴールペナルティエリア
    glBegin(GL_LINE_STRIP);
    glVertex2d(offsetX + 0.2268, offsetY - 0.085);
    glVertex2d(offsetX + 0.1995, offsetY - 0.085);
    glVertex2d(offsetX + 0.1995, offsetY + 0.075);
    glVertex2d(offsetX + 0.2268, offsetY + 0.075);
    glEnd();

    // 黄ゴールペナルティエリア
    glBegin(GL_LINE_STRIP);
    glVertex2d(offsetX - 0.2268, offsetY - 0.135);
    glVertex2d(offsetX - 0.1695, offsetY - 0.135);
    glVertex2d(offsetX - 0.1695, offsetY + 0.125);
    glVertex2d(offsetX - 0.2268, offsetY + 0.125);
    glEnd();

    // 黄ゴールゴールエリア
    glBegin(GL_LINE_STRIP);
    glVertex2d(offsetX - 0.2268, offsetY - 0.085);
    glVertex2d(offsetX - 0.1995, offsetY - 0.085);
    glVertex2d(offsetX - 0.1995, offsetY + 0.075);
    glVertex2d(offsetX - 0.2268, offsetY + 0.075);
    glEnd();

    // センターサークル
    double radius = 1.0;
    glBegin(GL_LINE_LOOP);
    glColor4f(1, 1, 1 , 0.3*alpha);
    int div = 100;
    for (int i = 0; i < div; i++) glVertex3f(offsetX + radius*0.05*cos(i*2*M_PI/div), offsetY + radius*0.08*sin(i*2*M_PI/div), 1);
    glEnd();

    // 青ゴール外枠
    glBegin(GL_LINE_STRIP);
    glVertex2d(offsetX + 0.2285, offsetY - 0.055);
    glVertex2d(offsetX + 0.2425, offsetY - 0.055);
    glVertex2d(offsetX + 0.2425, offsetY + 0.045);
    glVertex2d(offsetX + 0.2285, offsetY + 0.045);
    glEnd();

    // 黄ゴール外枠
    glBegin(GL_LINE_STRIP);
    glVertex2d(offsetX - 0.2285, offsetY - 0.055);
    glVertex2d(offsetX - 0.2425, offsetY - 0.055);
    glVertex2d(offsetX - 0.2425, offsetY + 0.045);
    glVertex2d(offsetX - 0.2285, offsetY + 0.045);
    glEnd();

    // 青ゴール
    glColor4f(0, 0, 1, 0.3*alpha);
    glBegin(GL_LINE_STRIP);
    glVertex2d(offsetX + 0.2285, offsetY - 0.053);
    glVertex2d(offsetX + 0.2425, offsetY - 0.053);
    glVertex2d(offsetX + 0.2425, offsetY + 0.041);
    glVertex2d(offsetX + 0.2285, offsetY + 0.041);
    glEnd();
    
    // 黄ゴール
    glColor4f(1, 1, 0, 0.3*alpha);
    glBegin(GL_LINE_STRIP);
    glVertex2d(offsetX - 0.2285, offsetY - 0.053);
    glVertex2d(offsetX - 0.2425, offsetY - 0.053);
    glVertex2d(offsetX - 0.2425, offsetY + 0.041);
    glVertex2d(offsetX - 0.2285, offsetY + 0.041);
    glEnd();

    // 敵ロボット
    for(int i = 0; i < MAX_ROBOT_NUM; i++){
        if (enemy[i].available) {
            const dReal *enemy_xyz = dBodyGetPosition(enemy[i]);
            double x = enemy_xyz[0] * 0.025;
            double y = enemy_xyz[1] * 0.04;
            glPointSize(8);
            glColor4f(1, 1, 1, alpha);
            glBegin(GL_POINTS);
            glVertex2f(x + offsetX, y + offsetY);
            glEnd();
        }
    }

    // ロボット
    for(int i = 0; i < MAX_ROBOT_NUM; i++){
        if (robot[i].available) {
            glPointSize(8);
            glColor4f(0.1f, 0.1f, 0.1f, alpha);
            glBegin(GL_POINTS);
            const dReal *robot_xyz = dBodyGetPosition(robot[i]);
            double x = robot_xyz[0] * 0.025;
            double y = robot_xyz[1] * 0.04;
            glVertex2f(x + offsetX, y + offsetY);
            glEnd();
        }
    }

    // ボール
    glPointSize(5);
    glColor4f(1, 0, 0, alpha);
    glBegin(GL_POINTS);
    const dReal *ball_xyz = dBodyGetPosition(ball);
    double x = ball_xyz[0] * 0.025;
    double y = ball_xyz[1] * 0.04;
    glVertex2f(x + offsetX, y + offsetY);
    glEnd();

	// OpenGL設定
	//glPopAttrib();
	//glEnable(GL_TEXTURE_2D);
	//glEnable(GL_LIGHTING);
    glDisable(GL_BLEND);
    glEnable(GL_TEXTURE_2D);
    glEnable(GL_LIGHTING);
    glEnable(GL_DEPTH_TEST);

	// 2D→3D変換
	glMatrixMode(GL_PROJECTION);
	glLoadMatrixf(proj);
	glMatrixMode(GL_MODELVIEW);
	glLoadMatrixf(model);
}