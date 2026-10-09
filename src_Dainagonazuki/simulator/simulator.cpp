#include ".\simulator.h"

// グローバル変数たち
int playerID = 0;
int robotNum, enemyNum;
int refbox = Action::Stop;
dtWorld world;
dtObject ball;
Field field;
Robot robot[MAX_ROBOT_NUM];
Enemy enemy[MAX_ROBOT_NUM];

//-----------------------------------------------------------------------------
// make(引数なし) 
// 作成
// 戻り値 なし
//-----------------------------------------------------------------------------
void make(void)
{
    // フィールド
    field.make(world);

    // ボール
    dReal ball_m = 0.45, ball_r = 0.11;
    ball.sphere(world, ball_m, ball_r);
    ball.setPosition(0.0, 0.0, 0.5);

    // ロボットの台数
	robotNum = 5; // muIniGet("SIMULATOR", "ROBOT_NUM");
	enemyNum = 5; // muIniGet("SIMULATOR", "ENEMY_NUM");

    // ロボットの位置
    const dReal Z = 0.1;
    const dReal robotPos[][3] = {{-8.0,  0.0, Z}, {-0.5,  0.0, Z}, { 2.0, -3.0, Z}, {-3.0,  3.0, Z}, {-5.0,  0.0, Z}, {-5.0, -2.0, Z}};
    const dReal enemyPos[][3] = {{ 8.0,  0.0, Z}, { 5.0,  1.0, Z}, { 4.5, -2.0, Z}, { 2.0,  3.0, Z}, { 5.0, -2.0, Z}, { 5.0,  2.0, Z}};

    // ロボットを作る
    for (int i = 0; i < robotNum; i++) {
        char name[16];
        sprintf(name, "ROBOT%d", i + 1);
        robot[i].make(name, world, robotPos[i]);
    }
    for (int i = 0; i < enemyNum; i++) {
        char name[16];
        sprintf(name, "ENEMY%d", i + 1);
        enemy[i].make(name, world, enemyPos[i]);
    }
	// goalieなし
	/*for (int i = 1; i < robotNum; i++) {
		char name[16];
		sprintf(name, "ROBOT%d", i + 1);
		robot[i].make(name, world, robotPos[i]);
	}
	for (int i = 1; i < enemyNum; i++) {
		char name[16];
		sprintf(name, "ENEMY%d", i + 1);
		enemy[i].make(name, world, enemyPos[i]);
	}*/

    refbox = Action::Stop;
}

//-----------------------------------------------------------------------------
// destroy(引数なし) 
// 破壊
// 戻り値 なし
//-----------------------------------------------------------------------------
void destroy(void)
{
    // フィールド破棄
    field.destroy();

    // ボール破棄
    ball.destroy();

    // ロボット破棄
    for (int i = 0; i < MAX_ROBOT_NUM; i++) robot[i].destroy();
    for (int i = 0; i < MAX_ROBOT_NUM; i++) enemy[i].destroy();
}

//-----------------------------------------------------------------------------
// draw(引数なし) 
// 描画
// 戻り値 なし
//-----------------------------------------------------------------------------
void draw(void)
{
    // ボール
    dsSetColor(1.0, 0.0, 0.0);
    ball.draw();

    // ロボット
    for (int i = 0; i < MAX_ROBOT_NUM; i++) robot[i].draw();
    for (int i = 0; i < MAX_ROBOT_NUM; i++) enemy[i].draw();

    // フィールド
    field.draw(robot, enemy, ball);

    // マップ表示
    drawMap(robot, enemy, ball);

    // ボールマーカー表示
    int x, y, z;
    dsProject(dBodyGetPosition(ball), &x, &y, &z);
    if (z <= 0) {
        RECT rect;
        GetClientRect((HWND)dsGetWindowHandle(), &rect);
        int width = rect.right - rect.left;
        int height = rect.bottom - rect.top;
        if (x < 10 || y < 10 || x > width || y > height) {
            if (x < 10) x = 10;
            if (y < 10) y = 10;
            if (x > width) x = width - 60;
            if (y > height) y = height - 10;
            dsSetColor(1.0, 0.0, 0.0);
            if (x > width/2) dsDrawText(x, y, "BALL●");
            else             dsDrawText(x, y, "●BALL");
        }
    }
}

//-----------------------------------------------------------------------------
// coachBox(味方用, 敵用)
// 各コマンド
// 戻り値 なし
//-----------------------------------------------------------------------------
void coachBox(int my, int opp)
{
    // 信号を更新
    refbox = my;

    // 味方
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        Data *data = (Data*)MapViewOfFile(robot[i], FILE_MAP_ALL_ACCESS, 0, 0, 0);
        if (data) {
            data->action = my;
            data->state = State::Init;
            UnmapViewOfFile(data);
        }
    }

    // 敵
    //for (int i = 0; i < MAX_ROBOT_NUM; i++) {
    //    Data *data = (Data*)MapViewOfFile(enemy[i], FILE_MAP_ALL_ACCESS, 0, 0, 0);
    //    if (data) {
    //        data->action = opp;
    //        data->state = State::Init;
    //        UnmapViewOfFile(data);
    //    }
    //}
}

//-----------------------------------------------------------------------------
// command(コマンド)
// 各コマンド
// 戻り値 なし
//-----------------------------------------------------------------------------
void command(int cmd)
{
    float angle;
    float xyz[3], hpr[3];
    const float power = 5.0;
    static int mode = 0;

    // ボール位置
    static dReal last_ball_pos[3];
    const dReal *ball_pos = dBodyGetPosition(ball);

    switch (cmd) {
        // リセット
        case 'r':
            destroy();
            world = dJointGroupCreate(0);
            make();
            mode = 0;
            for (int i = 0; i < 3; i++) last_ball_pos[i] = ball_pos[i];
            break;

        // スタート/ストップ
        case 's':
            mode ^= 1;
            if (mode) coachBox(Action::Start, Action::Start);
            else      coachBox(Action::Stop,  Action::Stop);
            break;

        // キックオフ(Shiftで切り替え)
        case '1':
            mode = 0;
            dBodySetLinearVel(ball, 0.0, 0.0, 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            dBodySetPosition(ball, 0.0, 0.0, 1.0);
            coachBox(Action::Position::MyKickOff, Action::Position::OppKickOff);
            break;
        case '!':
            mode = 0;
            dBodySetLinearVel(ball, 0.0, 0.0, 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            dBodySetPosition(ball, 0.0, 0.0, 1.0);
            coachBox(Action::Position::OppKickOff, Action::Position::MyKickOff);
            break;

        // ペナルティキック(Shiftで切り替え)
        case '6':
            mode = 0;
            dBodySetLinearVel(ball, 0.0, 0.0, 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            dBodySetPosition(ball, 6.0, 0.0, 1.0);
            coachBox(Action::Position::MyPenaltyKick, Action::Position::OppPenaltyKick);
            break;
        case '&':
            mode = 0;
            dBodySetLinearVel(ball, 0.0, 0.0, 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            dBodySetPosition(ball, -6.0, 0.0, 1.0);
            coachBox(Action::Position::OppPenaltyKick, Action::Position::MyPenaltyKick);
            break;

        // ゴールキック(Shiftで切り替え)
        case '4':
            mode = 0;
            dBodySetLinearVel(ball, 0.0, 0.0, 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            dBodySetPosition(ball, -6.0, (ball_pos[1] > 0.0) ? 3.0 : -3.0, 1.0);
            coachBox(Action::Position::MyGoalKick, Action::Position::OppGoalKick);
            break;
        case '$':
            mode = 0;
            dBodySetLinearVel(ball, 0.0, 0.0, 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            dBodySetPosition(ball, 6.0, (ball_pos[1] > 0.0) ? 3.0 : -3.0, 1.0);
            coachBox(Action::Position::OppGoalKick, Action::Position::MyGoalKick);
            break;

        // コーナーキック(Shiftで切り替え)
        case '5':
            mode = 0;
            dBodySetLinearVel(ball, 0.0, 0.0, 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            dBodySetPosition(ball, 8.5, (ball_pos[1] > 0.0) ? 5.5 : -5.5, 1.0);
            coachBox(Action::Position::MyCornerKick, Action::Position::OppCornerKick);
            break;
        case '%':
            mode = 0;
            dBodySetLinearVel(ball, 0.0, 0.0, 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            dBodySetPosition(ball, -8.5, (ball_pos[1] > 0.0) ? 5.5 : -5.5, 1.0);
            coachBox(Action::Position::OppCornerKick,  Action::Position::MyCornerKick);
            break;
            
        // その他のセットプレイ(Shiftで切り替え)
        case '2': mode = 0; coachBox(Action::Position::MyFreeKick,     Action::Position::OppFreeKick); break;
        case '3': mode = 0; coachBox(Action::Position::MyThrowIn,      Action::Position::OppThrowIn);  break;
        case '7': mode = 0; coachBox(Action::DropBall,                 Action::DropBall);              break;
        case '"': mode = 0; coachBox(Action::Position::OppFreeKick,    Action::Position::MyFreeKick);  break;
        case '#': mode = 0; coachBox(Action::Position::OppThrowIn,     Action::Position::MyThrowIn);   break;

            // ボールを画面手前に移動
        case 'k':
            dsGetViewpoint(xyz, hpr);
            angle = (hpr[0] + 180.0) * DEG_TO_RAD;
            dBodySetLinearVel(ball, power*cos(angle), power*sin(angle), 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            break;

        // ボールを画面奥に移動
        case 'i':
            dsGetViewpoint(xyz, hpr);
            angle = hpr[0] * DEG_TO_RAD;
            dBodySetLinearVel(ball, power*cos(angle), power*sin(angle), 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            break;

        // ボールを画面右に移動
        case 'l':
            dsGetViewpoint(xyz, hpr);
            angle = (hpr[0] - 90.0) * DEG_TO_RAD;
            dBodySetLinearVel(ball, power*cos(angle), power*sin(angle), 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0 );
            break;

        // ボールを画面左に移動
        case 'j':
            dsGetViewpoint(xyz, hpr);
            angle = (hpr[0] + 90.0) * DEG_TO_RAD;
            dBodySetLinearVel(ball, power*cos(angle), power*sin(angle), 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            break;
        
        // ボールを止める
        case ';':
            dBodySetLinearVel(ball, 0.0, 0.0, 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            for (int i = 0; i < 3; i++) last_ball_pos[i] = ball_pos[i];
            break;
        
        // ボール位置をリセット
        case '+':
            dBodySetLinearVel(ball, 0.0, 0.0, 0.0);
            dBodySetAngularVel(ball, 0.0, 0.0, 0.0);
            dBodySetPosition(ball, last_ball_pos[0], last_ball_pos[1], last_ball_pos[2] + 0.5);
            break;

        // その他
        default:
            break;
    }
}

//-----------------------------------------------------------------------------
// simLoop(一時停止フラグ) 
// シミュレーションを実行する
// 戻り値 なし
//-----------------------------------------------------------------------------
void simLoop(int pause)
{
    // 表示
    dsSetColor(1.0, 1.0, 1.0);
    dsPrintf("1:KickOff 2:FreeKick 3: ThrowIn 4: GoalKick 5:CornerKick 6:PenaltyKick 7:DropBall");

    // データ取得
    getRobotData(robot, enemy, ball);
    getEnemyData(robot, enemy, ball);

    // ポーズ中
    if (pause) {
        // 操作説明
        dsSetColor(1.0, 1.0, 1.0);
        dsPrintf("ShiftキーでMy/Opp切り替え");
        dsPrintf("'S'でスタート/ストップ");
        dsPrintf("'R'でリセット");
        dsPrintf("'Q'と'W'でカメラ操作");
        dsPrintf("'V'で視点切り替え");
        dsPrintf("方向キー↑↓でロボットの移動 ←→で旋回");
        dsPrintf("'Z'でシュート");
        dsPrintf("'I' 'J' 'K' 'L' でボール移動");
        dsPrintf("'Esc'キーを押すと終了");

        // ポーズ表示
        RECT rect;
        GetClientRect((HWND)dsGetWindowHandle(), &rect);
        int x = (rect.right - rect.left) / 2.0;
        int y = (rect.bottom - rect.top) / 2.0;
        dsDrawText(x - 40, y - 0, "- PAUSED -");
    }
    // シミュレーション中
    else {
        // 画面表示
        switch (refbox) {
            case Action::Start:                    dsPrintf("[START]");                break; // スタート
            case Action::Position::MyKickOff:      dsPrintf("[KICK OFF CYAN]");        break; // キックオフ
            case Action::Position::OppKickOff:     dsPrintf("[KICK OFF MAGENTA]");     break; // 相手キックオフ
            case Action::Position::MyFreeKick:     dsPrintf("[FREE KICK CYAN]");       break; // フリーキック
            case Action::Position::OppFreeKick:    dsPrintf("[KICK OFF MAGENTA]");     break; // 相手フリーキック
            case Action::Position::MyThrowIn:      dsPrintf("[THROW IN CYAN]");        break; // スローイン
            case Action::Position::OppThrowIn:     dsPrintf("[THROW IN MAGENTA]");     break; // 相手スローイン
            case Action::Position::MyGoalKick:     dsPrintf("[GOAL KICK CYAN]");       break; // ゴールキック
            case Action::Position::OppGoalKick:    dsPrintf("[GOAL KICK MAGENTA]");    break; // 相手ゴールキック
            case Action::Position::MyCornerKick:   dsPrintf("[CORNER KICK CYAN]");     break; // コーナーキック
            case Action::Position::OppCornerKick:  dsPrintf("[CORNER KICK MAGENTA]");  break; // 相手コーナーキック
            case Action::Position::MyPenaltyKick:  dsPrintf("[PENALTY KICK CYAN]");    break; // ペナルティキック
            case Action::Position::OppPenaltyKick: dsPrintf("[PENALTY KICK MAGENTA]"); break; // 相手ペナルティキック
            case Action::DropBall:                 dsPrintf("[DROP BALL]");            break; // ドロップボール       
            default:                               dsPrintf("[STOP]");                 break; // その他
        }

        // ステップを進める
        world.step(dsElapsedTime());

        // カメラ
        view(robot, enemy, ball);

        // ロボット制御
        control(robot, enemy, ball);
    }

    // 描画
    draw();

    #if 0
    float xyz[3], hpr[3];
    dsGetViewpoint(xyz, hpr);
    if (xyz[2] > 3.0) {
        dsSetColor(1.0, 0.0, 0.0);
        
        dReal r = 2.0;
        const dReal *center = dBodyGetPosition(ball);
        int start = 90, end = 270;    
        dReal pos1[3], pos2[3], z = 0.1;
        pos1[0] = r * cos(start * DEG_TO_RAD) + center[0];  
        pos1[1] = r * sin(start * DEG_TO_RAD) + center[1];  
        pos1[2] = z;
        pos2[0] = r * cos(end * DEG_TO_RAD) + center[0];
        pos2[1] = r * sin(end * DEG_TO_RAD) + center[1];
        pos2[2] = z;
        dsDrawLine(pos1, pos2);
        for (int i = start; i <= end; i++) {
            pos2[0] = r * cos(i * DEG_TO_RAD) + center[0];
            pos2[1] = r * sin(i * DEG_TO_RAD) + center[1];
            pos2[2] = z;
            dsDrawLine(pos1, pos2);
            pos1[0] = pos2[0];
            pos1[1] = pos2[1];
            pos1[2] = pos2[2];
        }

        r = 0.5;
        start = 0;
        end = 360;
        pos1[0] = r * cos(start * DEG_TO_RAD) + center[0];  
        pos1[1] = r * sin(start * DEG_TO_RAD) + center[1];  
        pos1[2] = z;
        for (int i = start; i <= end; i++) {
            pos2[0] = r * cos(i * DEG_TO_RAD) + center[0];
            pos2[1] = r * sin(i * DEG_TO_RAD) + center[1];
            pos2[2] = z;
            dsDrawLine(pos1, pos2);
            pos1[0] = pos2[0];
            pos1[1] = pos2[1];
            pos1[2] = pos2[2];
        }
    }
    #endif


    // Escで終了
    if (GetAsyncKeyState(VK_ESCAPE)) dsStop();
}

//-----------------------------------------------------------------------------
// start(引数なし)
// 初期化
// 戻り値 なし
//-----------------------------------------------------------------------------
void start(void)
{
	// 操作説明
	printf("***************************************\n");
	printf("*        RoboCup MSL Simulator        *\n");
	printf("*           - Haw To Play -           *\n");
	printf("***************************************\n");
	printf("*                                     *\n");
	printf("* - Camera -                          *\n");
	printf("*    'Space' -- Camera On/Off         *\n");
	printf("*    'Q' 'W' -- Rotate camera         *\n");
	printf("*　  'V'     -- Change view           *\n");
	printf("*                                     *\n");
	printf("* - Move Robot -                      *\n");
	printf("*    'Up' 'Down' ----- Move           *\n");
	printf("*    'Left' 'Right' -- Turn           *\n");
	printf("*                                     *\n");
	printf("* - Others -                          *\n");
	printf("*　  'Z'  ---- Shoot                  *\n");
	printf("*　  'R'  ---- Reset                  *\n");
	printf("*　  'S'  ---- Start/Stop             *\n");
	printf("*                                     *\n");
	printf("***************************************\n\n");

    // 視点の設定
    float xyz[3] = {3.0, 0.0, 1.0};
    float hpr[3] = {180, -10.0, 0.0};
    dsSetViewpoint(xyz, hpr);

    // ワールドの生成
    world.create();

    // 生成
    make();
}

//-----------------------------------------------------------------------------
// stop(引数なし)
// 終了
// 戻り値 なし
//-----------------------------------------------------------------------------
void stop(void)
{
    // 破棄
    destroy();

    // ワールドの破棄
    world.destroy();
}

//-----------------------------------------------------------------------------
// main(引数の数, 引数の内容)
// メイン関数です
// 戻り値 0:正常終了
//-----------------------------------------------------------------------------
int main(int argc, char **argv)
{
    // ODE初期化
    dInitODE();

    // 設定
    dsFunctions fn;
    fn.start = &start;
    fn.stop = &stop;
    fn.step = &simLoop;
    fn.command = &command;
    fn.title = "RoboCup MSL Simulator";

    // シミュレーションループの開始
    dsSimulationLoop(argc, argv, 800, 500, &fn);

    // ODE終了
    dCloseODE();

    return 0;
}