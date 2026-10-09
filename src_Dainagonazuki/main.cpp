#include "config_manager.hpp"
#include "data/data.h"
#include "behavior/behavior.h"
#include "communication/communication.h"
#include "console/console.h"
#include "hardware/hardware.h"
#include "vision/vision.h"
#include "console/fpscount.h"
#include <wii.h>
#include <windows.h>
#include <thread>
#include <mutex>

// シミュレータ用
int simulator(int argc, char *argv[]);

bool main_loop = true;

int target_fps = 40;

// --------------------------------------------------------------------------
// SR_Thread(引数の数、引数リスト)
// ハードウェア送受信、行動決定関数です
// 戻り値 なし
// --------------------------------------------------------------------------
void SR_Thread(Data &data, Behavior &behavior, Hardware &hardware, mutex &mtx){
	//void SR_Thread(Data &data, Behavior &behavior, Hardware &hardware, Communication &comm, mutex &mtx){
	bool loop = true;

	static double last = muGetTickCount() - 33;

	// 周期上限の設定
	Fps fps(target_fps);

	// メインループが生きている間
	while (main_loop){

		double start;

		// ハードウェア受信
		start = muGetTickCount();
		if (!hardware.recv(data, mtx)) loop = false;
		data.looptime_hardware_recv = muGetTickCount() - start;

		// 行動
		start = muGetTickCount();
		if (!behavior.main(data)) loop = false;
		data.looptime_behavior_main = muGetTickCount() - start;

		// ハードウェア送信
		start = muGetTickCount();
		if (!hardware.send(data, mtx)) loop = false;
		data.looptime_hardware_send = muGetTickCount() - start;

		/*ループタイム計測*/
		data.SRloopTime = muGetTickCount() - last;
		last = muGetTickCount();

		fps.Update();
	}

}

// --------------------------------------------------------------------------
// SR_Thread(引数の数、引数リスト)
// ハードウェア送受信、行動決定関数です
// 戻り値 なし
// --------------------------------------------------------------------------
void Wifi_SR_Thread(Data &data, Communication &comm, mutex &mtx){

	static double last = muGetTickCount() - 33;

	// 周期上限の設定
	Fps fps(target_fps);

	// メインループが生きている間
	while (main_loop){

		/*ループタイム計測（新）*/
		data.WifiSRloopTime = muGetTickCount() - last;
		last = muGetTickCount();

		// Wifi受信
		comm.recv(data);

		fps.Update();
	}

}

// --------------------------------------------------------------------------
// main(引数の数、引数リスト)
// メイン関数です
// 戻り値 正常終了:0 エラー:-1
// --------------------------------------------------------------------------

int main(int argc, char **argv)
{
	// 設定ファイル
	Config::Manager config = Config::Manager(DIR_CONFIG, FILE_CONFIG);

	// シミュレーションモード
	if (argc > 0) {
		if (!strcmp(argv[0], "-simulator")) return simulator(argc, argv); 
	}

	// 変数宣言
	Data		  data(&config);
	Behavior      behavior(&config);
	Vision        vision(&config);
	Communication comm(&config);
	Hardware      hardware(&config);
	Console       console(&config);

	config.saveToFile(true); // タイムスタンプ付きでlogフォルダに保存

	// スタートアップメッセージ
	printf("Welcome to Player Ver.16\n");

	// 役立つTips
	muShowTips("tips.txt");

	// 起動画面を表示
	muShowSplash(FILE_SPLASH);

	// Wiiリモコン初期化
	InitWii();

	// 初期化
	if (!hardware.initialize(data)) return -1;
	if (!comm.initialize(data))     return -1;
	if (!vision.initialize(data, hardware.pCamera))   return -1;
	if (!behavior.initialize(data)) return -1;
	if (!console.initialize(data))  return -1;

	// 起動画面を隠す
	muHideSplash();

	// Wiiリモコン振動
	WiiRumble(300);

	//「こ、こいつ、動くぞ！」
	//PlaySound(FILE_START_SOUND, NULL, SND_ASYNC);


#if OUTPUT_LOG
	// ログファイルの準備
	char filename1[256];
	char filename2[256];
	char filename3[256];
	char filename6[256]; //運動学実験ログ　筑紫
	char filename10[256]; //ディフェンスログ　松本
	//char minamizaki[256]; //南崎2017

	SYSTEMTIME st;
	GetLocalTime(&st);
	sprintf(filename1, DIR_LOG_FILE1 "log%d%02d%02d%02d%02d%02d_1.csv", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
	sprintf(filename2, DIR_LOG_FILE2 "log%d%02d%02d%02d%02d%02d_2.csv", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
	sprintf(filename3, DIR_LOG_FILE3 "log%d%02d%02d%02d%02d%02d_3.csv", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
	sprintf(filename6, DIR_LOG_CHIKUSHI "log%d%02d%02d%02d%02d%02d_6.csv", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
	sprintf(filename10, DIR_LOG_MACHIDA "log%d%02d%02d%02d%02d%02d_10.csv", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
	//sprintf(minamizaki, DIR_LOG_MINAMI "log%d%02d%02d%02d%02d%02d_minamizaki.csv", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);


	FILE *log_file1 = fopen(filename1, "w");
	FILE *log_file2 = fopen(filename2, "w");
	FILE *log_file3 = fopen(filename3, "w");
	FILE *log_file6 = fopen(filename6, "w");
	FILE *log_file10 = fopen(filename10, "w");
	//FILE *log_file11 = fopen(minamizaki, "w");


	//if (log_file) fprintf(log_file, "time[ms], pos_x[m], pos_y[m], pos_angle[rad], confidence\n");
	if (log_file1) fprintf(log_file1, "time[ms], pos_x[m], pos_y[m], pos_angle[rad], confidence, moveto_x, moveto_y, 指令値vx, 指令値vy, 指令値vr, odometry_verocity, odometry_angle, odometry_omega, ball_pos_x, ball_pos_y, ball_spd_x, ball_spd_y, ball_ang, haveBall, compass_ang, obs_dis, offenceState, data.state, data.role, dribble_goal_ang\n");
	if (log_file2) fprintf(log_file2, "time[ms], role, state, action, data.obstacles[0].position.x, data.obstacles[0].position.y, data.obstacles[1].position.x, data.obstacles[1].position.y, data.obstacles[2].position.x, data.obstacles[2].position.y, data.obstacles[3].position.x, data.obstacles[3].position.y, data.obstacles[4].position.x, data.obstacles[4].position.y, data.obstacles[5].position.x, data.obstacles[5].position.y, data.obstacles[6].position.x, data.obstacles[6].position.y, data.obstacles[7].position.x, data.obstacles[7].position.y, data.obstacles[0].speed.x, data.obstacles[0].speed.y, data.obstacles[1].speed.x, data.obstacles[1].speed.y, data.obstacles[2].speed.x, data.obstacles[2].speed.y, data.obstacles[3].speed.x, data.obstacles[3].speed.y, data.obstacles[4].speed.x, data.obstacles[4].speed.y, data.obstacles[5].speed.x, data.obstacles[5].speed.y, data.obstacles[6].speed.x, data.obstacles[6].speed.y, data.obstacles[7].speed.x, data.obstacles[7].speed.y, data.obstacles[0].distance, data.obstacles[1].distance, data.obstacles[2].distance, data.obstacles[3].distance, data.obstacles[4].distance, data.obstacles[5].distance, data.obstacles[6].distance, data.obstacles[7].distance\n");
	if (log_file3) fprintf(log_file3, "time[ms], 電流値1, 電流値2，電流値3, 回転数1, 回転数2, 回転数3, スリップ1, スリップ2, スリップ3\n");
	if (log_file6) fprintf(log_file6, "time[ms], ロボット速度(X), ロボット速度(Y), ロボット角速度, 目標速度(X), 目標速度(Y), 目標角速度, モータ0, モータ1, モータ2, モータ3, モータ4, モータ0(目標値), モータ1(目標値), モータ2(目標値), モータ3(目標値), モータ4(目標値), HaveBall\n");
	if (log_file10) fprintf(log_file10, "time[ms], role, state, action, pos_x[m], pos_y[m], pos_angle[rad], moveto_x, moveto_y, haveball, buddy.role, buddy.x, buddy.y, buddy.angle, buddy.haveball, opponent[0].x, opponent[0].y, opponent[1].x, opponent[1].y, opponent[2].x, opponent[2].y, opponent[3].x, opponent[3].y, opponent[4].x, opponent[4].y, opponent[5].x, opponent[5].y, opponent[6].x, opponent[6].y, opponent[7].x, opponent[7].y, ball_pos_x, ball_pos_y, df_role\n");
	//if (minamizaki) fprintf(log_file11, "winner_probability, winner_situation, winner_attacker_state, , winner_distance, winner_angle, winner_target_x, winner_target_y, winner_shootline_available, winner_kick_flag, winner_pass_target_role, winner_pass_received, winner_dribble_range_flag, winner_pass_available_id[0], pass_available_id[1], pass_available_id[2], pass_available_id[3], pass_available_id[4], tume_p, kuzushi[0]_p, kuzushi[1]_p, kuzushi[2]_p, kuzushi[3]_p,kuzushi[4]_p\n");

#endif

	// ミューテックス
	std::mutex mtx;

#if MULTITHREAD
	// モータドライバ送受信、サーボスイッチ読み取り
	thread SRThread(SR_Thread, ref(data), ref(behavior), ref(hardware), ref(mtx));
	// Wifi送受信スレッド
	thread WifiSRThread(Wifi_SR_Thread, ref(data), ref(comm), ref(mtx));

	//他のスレッドから直接アクセスすることができなくなる
	SRThread.detach();
	WifiSRThread.detach();
	
	
#endif

	// ループタイム計測用
	double last = muGetTickCount() - 33;

	// 周期上限の設定
	Fps fps(target_fps);
	// メインループ (Escで終了)
	while (main_loop) {
		
		if (GetAsyncKeyState(VK_ESCAPE)) main_loop = false;
		
		// モード切替(距離校正)
		static int mode = 0;
		if (muKeyPush(VK_F1)) {
			data.debug = 1;
			data.state = State::Init;
			data.action = (data.action != Action::CalibDistance) ? Action::CalibDistance : Action::Stop;
		}
		
		// モード切替(色調整)
		if (muKeyPush(VK_F2)) {
			data.debug = 1;
			data.state = State::Init;
			data.action = Action::Stop;
		}
		
		// モード切替(コンパス校正)
		if (muKeyPush(VK_F3)) {
			//data.debug = 0;
			data.state = State::Init;
			data.action = (data.action != Action::CalibCompass) ? Action::CalibCompass : Action::Stop;
		}
		
		// モード切替(ボール距離校正)
		if (muKeyPush(VK_F4)) {
			data.state = State::Init;
			data.action = (data.action != Action::CalibBallDistance) ? Action::CalibBallDistance : Action::Stop;
		}
		
		// バッテリ残量
		data.battery = muGetBatteryState();

#if !MULTITHREAD
		// ハードウェア受信
		if (!hardware.recv(data, mtx)) break;

		// WiFi受信
		if (!comm.recv(data)) break;
#endif

		// 仲間の情報
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].available) {
				printf("team[%d] = ", data.teammates[i].id);
				printf("%3.2f ", data.teammates[i].ball.distance);
				printf("%3.2f ", data.teammates[i].ball.angle*RAD_TO_DEG);
				printf("%3.2f ", data.teammates[i].position.x);
				printf("%3.2f ", data.teammates[i].position.y);
				printf("%3.2f ", data.teammates[i].position.angle*RAD_TO_DEG);
				printf("\n");
			}
		}
		
		//プログラム開始時の時間
		double start;
		
		// ビジョン
		start = muGetTickCount();
		
		if (!vision.main(data)) break;
		
		data.looptime_vision_main = muGetTickCount() - start;
		
#if !MULTITHREAD
		// 行動
		if (!behavior.main(data)) break;

		// ハードウェア送信
		if (!hardware.send(data, mtx))  break;
#endif

		// WiFi送信
		start = muGetTickCount();
		if (!comm.send(data)) break;
		data.looptime_comm_send = muGetTickCount() - start;
		
		// コンソール出力
		start = muGetTickCount();
		if (!console.main(data)) break;
		data.looptime_console_main = muGetTickCount() - start;
		
#if OUTPUT_LOG
		// ログ出力
		//if (log_file) fprintf(log_file, "%f, %f, %f, %f, %f\n",muGetTickCount(), data.position.x, data.position.y, data.position.angle, data.position.confidence);
		//if (log_file) fprintf(log_file, "%f, %f, %f, %f, %f, %f, %f%f\n",muGetTickCount(), data.position.x, data.position.y, data.position.angle, data.position.confidence, hardware.faulhaber.command.x, HardwareData.FAULHABER.command.y, hardware.faulhaber.command.theta); //, data,hardware.compass
		if (log_file1) fprintf(log_file1, "%f, %f, %f, %f, %f,   %f, %f, %f, %f, %f,   %f, %f, %f, %f, %f,   %f, %f, %f, %d, %f, %f, %d, %d, %d, %f\n",
			muGetTickCount(),
			data.position.x, data.position.y, data.position.angle,
			data.position.conf_log,
			data.moveto_position.x, data.moveto_position.y,
			data.hardware.motors.command.vx, data.hardware.motors.command.vy, data.hardware.motors.command.vr,
			data.odometry.velocity, data.odometry.angle, data.odometry.omega,

			data.ball.position.x, data.ball.position.y,
			data.ball.speed.x, data.ball.speed.y,
			data.ball.angle,
			data.haveBall,
			data.hardware.compass,
			data.obstacles[0].distance,
			data.O_state,
			data.state,
			data.role,
			data.dribble_goal.angle
			);

		if (log_file2) fprintf(log_file2, "%f, %d, %d, %d, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f\n",
			muGetTickCount(),
			data.role, data.state, data.action,
			data.obstacles[0].position.x, data.obstacles[0].position.y,
			data.obstacles[1].position.x, data.obstacles[1].position.y,
			data.obstacles[2].position.x, data.obstacles[2].position.y,
			data.obstacles[3].position.x, data.obstacles[3].position.y,
			data.obstacles[4].position.x, data.obstacles[4].position.y,
			data.obstacles[5].position.x, data.obstacles[5].position.y,
			data.obstacles[6].position.x, data.obstacles[6].position.y,
			data.obstacles[7].position.x, data.obstacles[7].position.y,
			data.obstacles[0].speed.x, data.obstacles[0].speed.y,
			data.obstacles[1].speed.x, data.obstacles[1].speed.y,
			data.obstacles[2].speed.x, data.obstacles[2].speed.y,
			data.obstacles[3].speed.x, data.obstacles[3].speed.y,
			data.obstacles[4].speed.x, data.obstacles[4].speed.y,
			data.obstacles[5].speed.x, data.obstacles[5].speed.y,
			data.obstacles[6].speed.x, data.obstacles[6].speed.y,
			data.obstacles[7].speed.x, data.obstacles[7].speed.y,
			data.obstacles[0].distance, 
			data.obstacles[1].distance,
			data.obstacles[2].distance,
			data.obstacles[3].distance,
			data.obstacles[4].distance,
			data.obstacles[5].distance,
			data.obstacles[6].distance,
			data.obstacles[7].distance
			);

		if (log_file3) fprintf(log_file3, "%f, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d\n",
			muGetTickCount(),
			data.hardware.motorscurrent[0],
			data.hardware.motorscurrent[1],
			data.hardware.motorscurrent[2],
			data.hardware.MoterRPM[0],
			data.hardware.MoterRPM[1],
			data.hardware.MoterRPM[2],
			data.hardware.MoterRPM[3],
			data.hardware.MoterRPM[4],
			data.hardware.MotorSlip[0],
			data.hardware.MotorSlip[1],
			data.hardware.MotorSlip[2]
			);


		// 運動学検証ログ　筑紫
		if (log_file6) fprintf(log_file6, "%f, %f, %f, %f, %f, %f, %f, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %f, %f, %f\n",
			muGetTickCount(),
			data.hardware.motors.real.vx,
			data.hardware.motors.real.vy,
			data.hardware.motors.real.vr,
			data.hardware.com.motor.vx,
			data.hardware.com.motor.vy,
			data.hardware.com.motor.vr,
			data.hardware.MoterRPM[0],
			data.hardware.MoterRPM[1],
			data.hardware.MoterRPM[2],
			data.hardware.MoterRPM[3],
			data.hardware.MoterRPM[4],
			data.hardware.TargetMoterRPM[0],
			data.hardware.TargetMoterRPM[1],
			data.hardware.TargetMoterRPM[2],
			data.hardware.TargetMoterRPM[3],
			data.hardware.TargetMoterRPM[4],
			data.haveBall,
			data.position.x,
			data.position.y,
			data.position.angle
			);

	/*	if (log_file11) fprintf(log_file11, "%f, %d, %d, %f, %f, %f, %f, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %f, %f, %f, %f, %f, %f\n",
			behavior.winner.probability, 
			behavior.winner.situation, 
			behavior.winner.attacker_state, 
			behavior.winner.distance, 
			behavior.winner.angle, 
			behavior.winner.positon.x, 
			behavior.winner.positon.y, 
			behavior.winner.shoot_line_available, 
			behavior.winner.kick_flag, 
			behavior.winner.pass_target_role, 
			behavior.winner.pass_received, 
			behavior.winner.dribble_range_flag, 
			behavior.pass_available_id[0], 
			behavior.pass_available_id[1], 
			behavior.pass_available_id[2], 
			behavior.pass_available_id[3], 
			behavior.pass_available_id[4], 
			behavior.tume.probability, 
			behavior.kuzushi[0].probability, 
			behavior.kuzushi[1].probability, 
			behavior.kuzushi[2].probability, 
			behavior.kuzushi[3].probability, 
			behavior.kuzushi[4].probability 
			);
*/
		// ディフェンスログ　松本
#if 1
		if (log_file10) fprintf(log_file10, "%f,  %d, %d, %d,   %f, %f, %f, %f, %f, %d,   %d, %f, %f, %f, %d,   %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f,   %f, %f,    %d\n",
			muGetTickCount(),
			data.role, data.state, data.action,
			data.position.x, data.position.y, data.position.angle, data.moveto_position.x, data.moveto_position.y, data.haveBall,
			data.buddy.role, data.buddy.position.x, data.buddy.position.y, data.buddy.position.angle, data.buddy.haveBall,
			data.opponents[0].position.x, data.opponents[0].position.y,
			data.opponents[1].position.x, data.opponents[1].position.y,
			data.opponents[2].position.x, data.opponents[2].position.y,
			data.opponents[3].position.x, data.opponents[3].position.y,
			data.opponents[4].position.x, data.opponents[4].position.y,
			data.opponents[5].position.x, data.opponents[5].position.y,
			data.opponents[6].position.x, data.opponents[6].position.y,
			data.opponents[7].position.x, data.opponents[7].position.y,
			data.ball.position.x, data.ball.position.y,
			data.df_role
			);
#endif


#endif
		// ループタイム計測用
		data.loopTime = muGetTickCount() - last;
		last = muGetTickCount();
		

		fps.Update();
		
	}

#if MULTITHREAD
	// モータドライバ送受信終了
	SRThread.~thread();
	WifiSRThread.~thread();
#endif

	// 終了
	hardware.finalize();
	console.finalize();
	behavior.finalize();
	comm.finalize();
	vision.finalize();

#if OUTPUT_LOG
	// ログ出力

	if (log_file1) fclose(log_file1);
	if (log_file2) fclose(log_file2);
	if (log_file3) fclose(log_file3);
#endif

	// Wiiリモコン終了
	CloseWii();

	// さようなら
	printf("See you.\n");

	// 上書き保存
	config.saveToFile(); 

	return 0;
}

// --------------------------------------------------------------------------
// simulator(引数の数、引数リスト)
// シミュレータ用のメイン関数です
// 戻り値 正常終了:0 エラー:1
// --------------------------------------------------------------------------
int simulator(int argc, char *argv[])
{

	Config::Manager config = Config::Manager(DIR_CONFIG, FILE_CONFIG);
	config.saveToFile(true);

	// クラス宣言
	Behavior behavior(&config);
	Data data(&config);

	if (!behavior.initialize(data)) return -1;

	// 引数チェック
	if (strcmp(argv[1], "-pipename") > 0) return -1;

	// メインループ
	while (1) {
		Sleep(0);
		// 共有メモリを開く
		HANDLE file = OpenFileMapping(FILE_MAP_ALL_ACCESS, FALSE, argv[2]);
		Data *data = (Data*)MapViewOfFile(file, FILE_MAP_ALL_ACCESS, 0, 0, 0);

		// 取得できなくなったら終了
		if (!data) {
			CloseHandle(file);
			break;
		}


		// 行動
		if (!behavior.main(*data)) break;

		// 親プロセスと同期
		Sleep(data->loopTime);

		// 閉じる
		UnmapViewOfFile(data);
		CloseHandle(file);
	}

	behavior.finalize();

	return 0;
}