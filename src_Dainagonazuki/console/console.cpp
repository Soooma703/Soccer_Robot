#include "./console.h"

// --------------------------------------------------------------------------
// Console::Console()
// コンストラクタです。Consoleクラスを生成する際に呼び出されます。
// --------------------------------------------------------------------------
Console::Console(Config::Manager *pCfg)
{
	pConfig = pCfg;
}

// --------------------------------------------------------------------------
// Console::~Console()
// デストラクタです。Consoleクラスを破棄する際に呼び出されます。
// --------------------------------------------------------------------------
Console::~Console()
{
}

// --------------------------------------------------------------------------
// Console::initialize(データ)
// コンソール初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Console::initialize(Data &data)
{
	// 画面の初期化
	con.setTitle("Player");
	con.clear();
	if (data.debug) con.move(506, 324, 580, 410);
	else            con.move(10, 10, 600, 510);
	con.setColor(15);

	// 色
	con.print(0, 1, "My Color  :");

	//servo_sw
	con.print(0, 2, "Servo SW  :");

	// ボール
	con.print(0, 3, "Ball      :");

	//ハブボール
	con.print(0, 4, "HaveBall  :");

	// 敵ゴール
	con.print(0, 5, "Opp Goal  :");

	// 味方ゴール
	con.print(0, 6, "My Goal   :");

	// 自己位置
	con.print(0, 7, "MyPosition:");

	//ループタイム
	con.print(0, 8, "LoopTime  :");

	// From CoachBox
	con.print(0, 9, "HALF      : ");

	//アクション
	//con.print(0, 10, "Opp NUM   :");
	//con.print(0, 10, "Action    :");


	//ロール
	con.print(0, 11, "Role      :");


	// 看板
	con.print(38, 2, "|￣￣￣￣￣￣￣￣|");
	con.print(38, 3, "|    DEBUG %d     |", data.debug);
	con.print(38, 4, "|＿＿＿＿＿＿＿＿|");
	con.print(38, 5, "    ∧ ∧ ||      ");
	con.print(38, 6, "   ( ﾟдﾟ)||      ");
	con.print(38, 7, "    /　 づΦ      ");

	// カーソル位置を設定
	con.setPosition(0, 12);

	return 1;
}

// --------------------------------------------------------------------------
// Console::main(データ)
// コンソール出力、リセット、FPS表示
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Console::main(Data &data)
{
	// ウィンドウ切り替え
	static int debug = data.debug;
	if (debug != data.debug) initialize(data);
	debug = data.debug;

	// FPS表示
	double now = muGetTickCount();
	static int fps_count = 0;
	static double fps_start_time = now;
	if (now - fps_start_time > 1000.0f) {
		char buf[256];
		sprintf(buf, "Player [%3.2ffps]", fps_count / (now - fps_start_time) * 1000.0f);
		con.setTitle(buf);
		fps_count = 0;
		fps_start_time = now;
	}
	else
		fps_count++;

	// 現在のカーソル位置以下をクリア
	DWORD dwWritten;
	CONSOLE_SCREEN_BUFFER_INFO cinf;
	GetConsoleScreenBufferInfo(con, &cinf);
	lastPosition.X = cinf.dwCursorPosition.X;
	lastPosition.Y = cinf.dwCursorPosition.Y;
	FillConsoleOutputCharacter(con, ' ', (cinf.dwSize.X * (cinf.dwSize.Y - cinf.dwCursorPosition.Y) - cinf.dwCursorPosition.X), lastPosition, &dwWritten);

	//色
	if (data.color == CYAN) {
		con.setColor(11);
		con.print(12, 1, "CYAN");
	}
	else if (data.color == MAGENTA){
		con.setColor(13);
		con.print(12, 1, "MAGENTA");
	}
	con.setColor(15);

	//servo_sw
	if (data.hardware.servo_switch == 0) {
		con.print(12, 2, "OFF");
	}
	else if (data.hardware.servo_switch == 1){
		con.print(12, 2, "ON ");
	}

	// ボール
	con.print(12, 3, "%3.2fm", data.ball.distance);
	con.print(20, 3, "%3.2f°", data.ball.angle * RAD_TO_DEG);
	con.print(28, 3, "Z:%3.2fm", data.ball.position.z);

	//HAVEBALL判定
	if (data.haveBall == 1){
		con.print(12, 4, "　　　　　　　　　　\n");
		con.setColor(13);
		con.print(12, 4, "Have Ball！！！！！\n");
	}
	else if (data.haveBall == 0){
		con.print(12, 4, "　　　　　　　　　　\n");
		con.setColor(15);
		con.print(12, 4, "I don't have ball...\n");
	}
	con.setColor(15);

	// 敵ゴール
	con.print(12, 5, "%3.2fm  %3.2f°      ", data.goal.distance, data.goal.angle * RAD_TO_DEG);

	// 味方ゴール
	con.print(12, 6, "%3.2fm  %3.2f°      ", data.myGoal.distance, data.myGoal.angle * RAD_TO_DEG);

	//// 自己位置
	con.print(12, 7, "X:%3.2f  Y:%3.2f  %3.2f°      ", data.position.x, data.position.y, data.position.angle * RAD_TO_DEG);

	con.print(0, 12, "haveposi  : X %3.2f Y %3.2f ", data.haveball_position.x, data.haveball_position.y);
	con.print(12, 13, "have %d ", data.team_haveball_role);
	con.print(12, 14, "near %d ", data.team_nearestball_role);
	con.print(12, 15, "2ndnear %d ", data.team_nearestball2nd_role);
	
	//// ループタイム表示
	con.print(12, 8, "SR_FPS %3.2f      ", 1000.0 / data.SRloopTime);

	//// From CoachBox
	if (data.half == 0) {
		con.print(12, 9, "FIRST");
	}
	else if (data.half == 1){
		con.print(12, 9, "SECOND");
	}
	else if (data.half == 3){
		con.print(12, 9, "???");
	}

	//con.print(12, 10, "%d", data.action);
	con.print(0, 16, "HaveBall Sensor :%4d", data.hardware.sensored_ball_distance);
	con.print(0, 18, "hardware.finger :%d", data.hardware.finger);
	con.print(0, 19, "hardware.R_fin:%d/%d", data.hardware.MoterRPM[3], data.hardware.TargetMoterRPM[3]);
	con.print(0, 20, "hardware.L_fin:%d/%d", data.hardware.MoterRPM[4], data.hardware.TargetMoterRPM[4]);
	con.print(0, 21, "ball.raw.distance:%lf", data.ball.raw.distance);
	con.print(0, 22, "ball.raw.angle:%lf", data.ball.raw.angle);
	
	//////障害物の数
	int i, num_ob=0;
	for (i = 0; i < MAX_OBSTACLE_NUM; ++i){
		if (data.obstacles[i].distance>0.0)	num_ob++;
	}
	con.print(0, 17, "Obstacles :%d", num_ob);

	static double max_looptime_vision_main   = 0.0;
	static double max_looptime_hardware_recv = 0.0;
	static double max_looptime_behavior_main = 0.0;
	static double max_looptime_hardware_send = 0.0;
	static double max_looptime_comm_send     = 0.0;
	static double max_looptime_console_main  = 0.0;
	static double max_looptime_recv_ballsensor = 0.0;
	static double max_loopTime = 0.0;
	static double max_looptime_reset = muGetTickCount();
	if ((muGetTickCount() - max_looptime_reset) > 5000) {
		max_looptime_vision_main = 0.0;
		max_looptime_hardware_recv = 0.0;
		max_looptime_behavior_main = 0.0;
		max_looptime_hardware_send = 0.0;
		max_looptime_comm_send = 0.0;
		max_looptime_console_main = 0.0;
		max_looptime_recv_ballsensor = 0.0;
		max_loopTime = 0.0;
		max_looptime_reset = muGetTickCount();
	}

	if (max_looptime_vision_main   < data.looptime_vision_main  ) max_looptime_vision_main   = data.looptime_vision_main;
	if (max_looptime_hardware_recv < data.looptime_hardware_recv) max_looptime_hardware_recv = data.looptime_hardware_recv;
	if (max_looptime_behavior_main < data.looptime_behavior_main) max_looptime_behavior_main = data.looptime_behavior_main;
	if (max_looptime_hardware_send < data.looptime_hardware_send) max_looptime_hardware_send = data.looptime_hardware_send;
	if (max_looptime_comm_send     < data.looptime_comm_send    ) max_looptime_comm_send     = data.looptime_comm_send;
	if (max_looptime_console_main  < data.looptime_console_main) max_looptime_console_main = data.looptime_console_main;
	if (max_looptime_recv_ballsensor  < data.looptime_recv_ballsensor) max_looptime_recv_ballsensor = data.looptime_recv_ballsensor;
	if (max_loopTime               < data.loopTime              ) max_loopTime               = data.loopTime;

	con.print(28, 10, "vision_main   = %4.1f (%4.1f) ", data.looptime_vision_main  , max_looptime_vision_main);
	con.print(28, 11, "hardware_recv = %4.1f (%4.1f) ", data.looptime_hardware_recv, max_looptime_hardware_recv);
	con.print(28, 12, "behavior_main = %4.1f (%4.1f) ", data.looptime_behavior_main, max_looptime_behavior_main);
	con.print(28, 13, "hardware_send = %4.1f (%4.1f) ", data.looptime_hardware_send, max_looptime_hardware_send);
	con.print(28, 14, "comm_send     = %4.1f (%4.1f) ", data.looptime_comm_send,     max_looptime_comm_send);
	con.print(28, 15, "console_main  = %4.1f (%4.1f) ", data.looptime_console_main, max_looptime_console_main);
	con.print(28, 15, "recv_b_bsensor= %4.1f (%4.1f) ", data.looptime_recv_ballsensor, max_looptime_recv_ballsensor);
	con.print(28, 16, "loop_time     = %4.1f (%4.1f) ", data.loopTime, max_loopTime);
	if (data.state == State::SetPlay::Ready) {
		con.print(28, 17, "SetPlay = Ready (Send Pass) ");
	}
	else if (data.state == State::SetPlay::ReStart) {
		con.print(28, 17, "SetPlay = ReStart (Receive Pass) ");
	}
	else {
		con.print(28, 17, "SetPlay = %d ", data.state);
	}

	con.print(28, 18, "pp_state = %d  ", data.passpractice_state);

	////ロール
	con.print(12, 11 ,"%f", data.passdeg.raw.angle);
	//con.print(12, 11, "%d", data.role);

	// 仲間の情報
	/*for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		if (data.teammates[i].available) {
			con.print(0, 13 + i, "team[%d] = ", data.teammates[i].id + 1);
			con.print(15, 13 + i, "%d ", data.teammates[i].action);
			con.print(25, 13 + i, "%3.2f ", data.teammates[i].position.x);
			con.print(30, 13 + i, "%3.2f ", data.teammates[i].position.y);
			con.print(35, 13 + i, "%3.2f ", data.teammates[i].position.angle*RAD_TO_DEG);
			con.print(40, 13 + i, "%d ", data.teammates[i].role);
		}
		else{

		}
	}*/
	//con.print(12, 15, "teamhaveball = %d",data.team_haveBall);
	//con.print(12, 16, "haveball = %d", data.haveBall);

	//con.print(12, 16, "つめ確率 = %3.2f", data.attacker.probability);

	if (data.action == Action::Stop) con.print(0, 10, "Action::Stop");// キックオフ
	if (data.action == Action::Run::MyKickOff) con.print(0, 21,      "Action::Run::MyKickOff");// キックオフ
	if (data.action == Action::Position::MyKickOff) con.print(0, 21, "Action::Position::MyKickOff");// キックオフ
	if (data.action == Action::Run::OppKickOff) con.print(0, 21,     "Action::Run::OppKickOff");// キックオフ
	if (data.action == Action::Position::OppKickOff) con.print(0, 21,      "Action::Position::OppKickOff");// キックオフ
	if (data.action == Action::Run::MyFreeKick) con.print(0, 21, "Action::Run::MyFreeKick");// キックオフ
	if (data.action == Action::Position::MyFreeKick) con.print(0, 21, "Action::Position::MyFreeKick"); // キックオフ
	if (data.action == Action::Run::OppFreeKick) con.print(0, 21, "Action::Run::OppFreeKick");// キックオフ
	if (data.action == Action::Position::OppFreeKick) con.print(0, 21, "Action::Position::OppFreeKick");// キックオフ
	if (data.action == Action::Run::MyThrowIn) con.print(0, 21, "Action::Run::MyThrowIn");// キックオフ
	if (data.action == Action::Position::MyThrowIn) con.print(0, 21, "Action::Position::MyThrowIn");// キックオフ
	if (data.action == Action::Run::OppThrowIn) con.print(0, 21, "Action::Run::OppThrowIn");// キックオフ
	if (data.action == Action::Position::OppThrowIn) con.print(0, 21, "Action::Position::OppThrowIn");// キックオフ
	if (data.action == Action::Run::MyGoalKick) con.print(0, 21, "Action::Run::MyGoalKick");// キックオフ
	if (data.action == Action::Position::MyGoalKick) con.print(0, 21, "Action::Position::MyGoalKick");// キックオフ
	if (data.action == Action::Run::OppGoalKick) con.print(0, 21, "Action::Run::OppGoalKick");// キックオフ
	if (data.action == Action::Run::MyCornerKick) con.print(0, 21, "Action::Run::MyCornerKick");// キックオフ
	if (data.action == Action::Position::MyCornerKick) con.print(0, 21, "Action::Position::MyCornerKick");// キックオフ
	if (data.action == Action::Run::OppCornerKick) con.print(0, 21, "Action::Run::OppCornerKick");// キックオフ
	if (data.action == Action::Position::OppCornerKick) con.print(0, 21, "Action::Position::OppCornerKick");// キックオフ
	if (data.action == Action::Run::MyPenaltyKick) con.print(0, 21, "Action::Run::MyPenaltyKick");// キックオフ
	if (data.action == Action::Position::OppPenaltyKick) con.print(0, 21, "Action::Position::OppPenaltyKick");// キックオフ
	if (data.action == Action::Run::MyPenaltyKick) con.print(0, 21, "Action::Run::MyPenaltyKick");// キックオフ
	if (data.action == Action::Position::OppPenaltyKick) con.print(0, 21, "Action::Position::OppPenaltyKick");// キックオフ
	if (data.action == Action::DropBall) con.print(0, 21, "Action::DropBall");// キックオフ
	if (data.action == Action::MyGoal) con.print(0, 21, "Action::MyGoal");
	if (data.action == Action::OppGoal) con.print(0, 21, "Action::OppGoal");
	if (data.action == Action::CalibCompass) con.print(0, 21, "Action::CalibCompass");




	// 看板
	static double infoTime = muGetTickCount();
	if ((muGetTickCount() - infoTime) > 10000) {
		switch (rand() % 10) {
		case 0:
			con.print(38, 3, "|    My ID = %d   |", data.id);
			break;
		case 1:
			con.print(38, 3, "|  My Role = %d   |", data.role);
			if (data.role == Role::Alpha) con.print(38, 3, "|   私はαです   |");
			if (data.role == Role::Beta)  con.print(38, 3, "|   私はβです   |");
			break;
		case 2:
			con.print(38, 3, "|Loop Time = %.0fms|", (data.loopTime < 99) ? data.loopTime : 99);
			break;
		case 3:
			con.print(38, 3, "|   ほげほげ     |");
			break;
		case 4:
			con.print(38, 3, "|  Hello world.  |");
			break;
		default:
			con.print(38, 3, "| Battery = %3d％|", data.battery);
			break;
		}
		infoTime = muGetTickCount();
	}

	// カーソル位置を設定
	con.setPosition(0, 22);

	return 1;
}

// --------------------------------------------------------------------------
// Console::finalize(引数なし)
// コンソール出力の終了処理
// 戻り値 なし
// --------------------------------------------------------------------------
void Console::finalize()
{
	// カーソル位置セット
	if (lastPosition.Y > 0) SetConsoleCursorPosition(con, lastPosition);
}
