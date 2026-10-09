#include "./communication.h"

// --------------------------------------------------------------------------
// Communication::Communication()
// コンストラクタです。Communicationクラスを生成する際に呼び出されます。
// --------------------------------------------------------------------------
Communication::Communication(Config::Manager *pCfg)
{
	pConfig = pCfg;
}

// --------------------------------------------------------------------------
// Communication::~Communication()
// デストラクタです。Communicationクラスを破棄する際に呼び出されます。
// --------------------------------------------------------------------------
Communication::~Communication()
{
}

// --------------------------------------------------------------------------
// Communication::initialize(データ)
// 初期化
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Communication::initialize(Data &data)
{
	printf("Init. Communication...");

	// 通信初期化
	if (!sock.open(PORT_NO)) {
		muError("通信の初期化に失敗しました");
		return 0;
	}

	// マルチキャスト有効化
	//sock.multicast(MULTI_ADDR);

	// 自IP名を設定
	if (data.color == CYAN) sprintf(name, "RC%d", data.id);
	else                    sprintf(name, "RM%d", data.id);

	// テストデータ送信
	sock.sendf(COCKPIT_ADDR1, "%s:0,0,0,0,0,0,0,0,0,0", name);
	sock.sendf(COCKPIT_ADDR2, "%s:0,0,0,0,0,0,0,0,0,0", name);

	// 完了
	printf("OK!\n");

	return 1;
}

// -----------------------------------------------------------------------------------------
// Communication::recv(データ)
// 受信
// 戻り値 成功:1 失敗:0
// -----------------------------------------------------------------------------------------
int Communication::recv(Data &data)
{
	char addr[16];
	COMMDATA commdata;

	// Wiiリモコン
	if (!wiimote(data)) return 0;

	// 受信
	static int counter = 0;
	//int bytes = sock.recv(&commdata, sizeof(COMMDATA), addr);
	char tmp[1000] = {};
	int bytes = sock.recv((void *)&tmp, 1000, addr);
	//printf("counter = %d\n", counter);
	//printf("bytes  = : %d\n", bytes);

	// 何か受信した
	if (bytes > 0) {
		//printf("bytes = %d\n", bytes);
		//printf("addr = %s\n", addr);
		//counter++;

		if (!strcmp(addr, COCKPIT_ADDR1) || !strcmp(addr, COCKPIT_ADDR2)) {
//			printf("addr = %s\n", addr);
//			printf("bytes = %d\n", bytes);

			struct COACH_BOX_RECV_t {
				struct StateVector_t {
					double x;
					double y;
					double angle;
				};

				int aliveNum;
				int color;
				int command[MAX_ROBOT_NUM];
				int state[MAX_ROBOT_NUM];
				double ball_distance[MAX_ROBOT_NUM];
				double ball_angle[MAX_ROBOT_NUM];
				double goal_distance[MAX_ROBOT_NUM];
				double goal_angle[MAX_ROBOT_NUM];
				double myGoal_distance[MAX_ROBOT_NUM];
				double myGoal_angle[MAX_ROBOT_NUM];
				double position_x[MAX_ROBOT_NUM];
				double position_y[MAX_ROBOT_NUM];
				double position_angle[MAX_ROBOT_NUM];
				int role[MAX_ROBOT_NUM];
				bool haveBall[MAX_ROBOT_NUM];
				double moveto_position_x[MAX_ROBOT_NUM];
				double moveto_position_y[MAX_ROBOT_NUM];
				double moveto_position_angle[MAX_ROBOT_NUM];
				double obstacle_position_distance[MAX_ROBOT_NUM];
				double obstacle_position_angle[MAX_ROBOT_NUM];
				StateVector_t state_vector[MAX_ROBOT_NUM];
			};

			COACH_BOX_RECV_t recv = {};

			// copy binary data tmp to recv
			memcpy((char *)&recv, tmp, sizeof(COACH_BOX_RECV_t));

			
			/*
			* push to data instance
			*/
			//data.half = recv.half;
			data.color = recv.color;
			
			int idx = data.id;

			//Start
			if (recv.command[idx] == COACH_Command::Start) data.action = Action::Start;
			//Stop
			if (recv.command[idx] == COACH_Command::Stop) data.action = Action::Stop;

			//Kickoff
			if (recv.command[idx] == COACH_Command::KickoffM) data.action = (data.color == MAGENTA ? Action::Position::MyKickOff : Action::Position::OppKickOff);
			if (recv.command[idx] == COACH_Command::KickoffC) data.action = (data.color == CYAN ? Action::Position::MyKickOff : Action::Position::OppKickOff);

			//FreeKick
			if (recv.command[idx] == COACH_Command::FreeKickM) data.action = (data.color == MAGENTA ? Action::Position::MyFreeKick : Action::Position::OppFreeKick);
			if (recv.command[idx] == COACH_Command::FreeKickC) data.action = (data.color == CYAN ? Action::Position::MyFreeKick : Action::Position::OppFreeKick);

			//GoalKick
			if (recv.command[idx] == COACH_Command::GoalKickM) data.action = (data.color == MAGENTA ? Action::Position::MyGoalKick : Action::Position::OppGoalKick);
			if (recv.command[idx] == COACH_Command::GoalKickC) data.action = (data.color == CYAN ? Action::Position::MyGoalKick : Action::Position::OppGoalKick);

			//CornerKick
			if (recv.command[idx] == COACH_Command::CornerKickM) data.action = (data.color == MAGENTA ? Action::Position::MyCornerKick : Action::Position::OppCornerKick);
			if (recv.command[idx] == COACH_Command::CornerKickC) data.action = (data.color == CYAN ? Action::Position::MyCornerKick : Action::Position::OppCornerKick);

			//Throwin
			if (recv.command[idx] == COACH_Command::ThrowinM) data.action = (data.color == MAGENTA ? Action::Position::MyThrowIn : Action::Position::OppThrowIn);
			if (recv.command[idx] == COACH_Command::ThrowinC) data.action = (data.color == CYAN ? Action::Position::MyThrowIn : Action::Position::OppThrowIn);

			//PenaltyKick
			if (recv.command[idx] == COACH_Command::PenaltyM) data.action = (data.color == MAGENTA ? Action::Position::MyPenaltyKick : Action::Position::OppPenaltyKick);
			if (recv.command[idx] == COACH_Command::PenaltyC) data.action = (data.color == CYAN ? Action::Position::MyPenaltyKick : Action::Position::OppPenaltyKick);

			//Goal
			if (recv.command[idx] == COACH_Command::GoalM) data.action = (data.color == MAGENTA ? Action::MyGoal : Action::OppGoal);
			if (recv.command[idx] == COACH_Command::GoalC) data.action = (data.color == CYAN ? Action::MyGoal : Action::OppGoal);

			if (recv.command[idx] == COACH_Command::DropBall) data.action = Action::DropBall;

			if (recv.command[idx] == COACH_Command::CalibCompass) data.action = (data.action != Action::CalibCompass) ? Action::CalibCompass : Action::Stop;


			data.coachBox.command = data.action;


			/*
			* push teammate data to data instance
			*/
			for (int i = 0; i < MAX_ROBOT_NUM; i++) {			
				data.teammates[i].available = 1;
				data.teammates[i].time = muGetTickCount();
				data.teammates[i].id = i + 1;
				//data.teammates[i].action = recv.action;
				data.teammates[i].state = recv.state[i];
				//data.teammates[i].role = recv.role[i];
				//data.teammates[i].formation = commdata.formation;
				data.teammates[i].haveBall = recv.haveBall[i];
				data.teammates[i].position.x = muFloat32(recv.position_x[i]);
				data.teammates[i].position.y = muFloat32(recv.position_y[i]);
				data.teammates[i].position.angle = muFloat32(recv.position_angle[i]);
				//data.teammates[i].position.confidence = muFloat32(commdata.position.confidence);
				//data.teammates[i].speed.x = muFloat32(commdata.speed.x);
				//data.teammates[i].speed.y = muFloat32(commdata.speed.y);
				data.teammates[i].ball.raw.angle = muFloat32(recv.ball_angle[i]);
				data.teammates[i].ball.raw.distance = muFloat32(recv.ball_distance[i]);
			}
			

		} // if data recieved from coach box



		/*
		// CoachBoxからの通信
		if (!strcmp(addr, COCKPIT_ADDR1) || !strcmp(addr, COCKPIT_ADDR2)) {

			// 文字列としてみなす
			counter++;
			char* buf = (char*)&commdata.action;
		    printf(" buffer:%s\n", buf);

			// セットプレイ用に状態を初期化
			data.state = State::Init;

			// ハーフ
			if (!strcmp("FIRST", buf)) {
				data.half = 0;
			}
			if (!strcmp("SECOND", buf)) {
				data.half = 1;
			}

			// チームカラー
			if (!strcmp("CYAN", buf)) {
				data.color = 0;
			}
			if (!strcmp("MAGENTA", buf)) {
				data.color = 1;
			}

			// スタート
			if (!strcmp("START", buf)) {
				data.action = Action::Start;
			}

			// ストップ
			if (!strcmp("STOP", buf)) data.action = Action::Stop;

			// ドロップボール
			if (!strcmp("DB", buf)) data.action = Action::DropBall;

			// キックオフ
			if (!strcmp("KM", buf)) data.action = (data.color == MAGENTA) ? Action::Position::MyKickOff : Action::Position::OppKickOff;
			if (!strcmp("KC", buf)) data.action = (data.color == CYAN) ? Action::Position::MyKickOff : Action::Position::OppKickOff;

			// フリーキック
			if (!strcmp("FM", buf)) data.action = (data.color == MAGENTA) ? Action::Position::MyFreeKick : Action::Position::OppFreeKick;
			if (!strcmp("FC", buf)) data.action = (data.color == CYAN) ? Action::Position::MyFreeKick : Action::Position::OppFreeKick;

			// ゴールキック
			if (!strcmp("GM", buf)) data.action = (data.color == MAGENTA) ? Action::Position::MyGoalKick : Action::Position::OppGoalKick;
			if (!strcmp("GC", buf)) data.action = (data.color == CYAN) ? Action::Position::MyGoalKick : Action::Position::OppGoalKick;

			// コーナーキック
			if (!strcmp("CM", buf)) data.action = (data.color == MAGENTA) ? Action::Position::MyCornerKick : Action::Position::OppCornerKick;
			if (!strcmp("CC", buf)) data.action = (data.color == CYAN) ? Action::Position::MyCornerKick : Action::Position::OppCornerKick;

			// スローイン
			if (!strcmp("TM", buf)) data.action = (data.color == MAGENTA) ? Action::Position::MyThrowIn : Action::Position::OppThrowIn;
			if (!strcmp("TC", buf)) data.action = (data.color == CYAN) ? Action::Position::MyThrowIn : Action::Position::OppThrowIn;

			// ペナルティキック
			if (!strcmp("PM", buf)) data.action = (data.color == MAGENTA) ? Action::Position::MyPenaltyKick : Action::Position::OppPenaltyKick;
			if (!strcmp("PC", buf)) data.action = (data.color == CYAN) ? Action::Position::MyPenaltyKick : Action::Position::OppPenaltyKick;

			// ゴール
			if (!strcmp("GOM", buf)) data.action = (data.color == MAGENTA) ? Action::MyGoal : Action::OppGoal;
			if (!strcmp("GOC", buf)) data.action = (data.color == CYAN) ? Action::MyGoal : Action::OppGoal;

			if (!strcmp("CLC", buf)) data.action = (data.action != Action::CalibCompass) ? Action::CalibCompass : Action::Stop;

			// リモート
			if (!strcmp("GO", buf)) data.action = Action::Remote::Go;             // Remote "GO"
			if (!strcmp("BACK", buf)) data.action = Action::Remote::Back;           // Remote "BACK"
			if (!strcmp("LEFT", buf)) data.action = Action::Remote::Left;           // Remote "LEFT"
			if (!strcmp("RIGHT", buf)) data.action = Action::Remote::Right;          // Remote "RIGHT"
			if (!strcmp("LT", buf)) data.action = Action::Remote::TurnLeft;       // Remote "L Turn"
			if (!strcmp("RT", buf)) data.action = Action::Remote::TurnRight;      // Remote "R Turn"

			// 指定座標に移動
			if (!strncmp("GOTO", buf, 4)) {
				data.action = Action::Remote::GoTo;
				sscanf(buf, "GOTO(%lf,%lf)", &data.coachBox.position.x, &data.coachBox.position.y);
			}

			// コーチボックスからの指令
			data.coachBox.command = data.action;
			
		}
		// ロボットからの通信
		else {
			strcpy((char *)&commdata, tmp);
			// データ落ちのチェック
			if (bytes == (int)sizeof(COMMDATA)) {
				// 同じチームカラーの仲間
				if (commdata.color == data.color && commdata.id != data.id) {
					// 配列番号
					int i = commdata.id - 1;

					// データ代入
					data.teammates[i].available = 1;
					data.teammates[i].time = muGetTickCount();
					data.teammates[i].id = commdata.id;
					data.teammates[i].action = commdata.action;
					data.teammates[i].state = commdata.state;
					data.teammates[i].role = commdata.role;
					data.teammates[i].formation = commdata.formation;
					data.teammates[i].haveBall = commdata.haveBall;
					data.teammates[i].position.x = muFloat32(commdata.position.x);
					data.teammates[i].position.y = muFloat32(commdata.position.y);
					data.teammates[i].position.angle = muFloat32(commdata.position.angle);
					data.teammates[i].position.confidence = muFloat32(commdata.position.confidence);
					data.teammates[i].speed.x = muFloat32(commdata.speed.x);
					data.teammates[i].speed.y = muFloat32(commdata.speed.y);
					data.teammates[i].ball.raw.angle = muFloat32(commdata.ball.angle);
					data.teammates[i].ball.raw.distance = muFloat32(commdata.ball.distance);
					//double test[MAX_OBSTACLE_NUM] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
					for (int j = 0; j < MAX_ROBOT_NUM; j++) data.teammates[i].orders[j] = commdata.orders[j];
					for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
						data.teammates[i].obstacles[j].raw.distance = -1.0;
						data.teammates[i].obstacles[j].raw.angle = -1.0;
						//if (data.teammates[i].obstacles[j].raw.distance > 0.0 && data.teammates[i].obstacles[j].raw.distance < 10){
						if (muFloat32(commdata.obstacles[j].distance) > 0.0 && muFloat32(commdata.obstacles[j].distance) < 10){ //minamizaki_20171204
								data.teammates[i].obstacles[j].raw.angle = muFloat32(commdata.obstacles[j].angle);
							data.teammates[i].obstacles[j].raw.distance = muFloat32(commdata.obstacles[j].distance);
							//test[j] = muFloat32(commdata.obstacles[j].distance);
							//if (i == 4) printf("%d :::: %f\n", j, data.teammates[i].obstacles[j].raw.distance);
						}
					}
				}
			}
		}
		*/
	} // end IF data available

	// 仲間の生死チェック
	for (int i = 0; i < MAX_ROBOT_NUM; i++) {
		// 生きている
		if (muGetTickCount() - data.teammates[i].time < 3000) {
			// 位置を更新
			data.teammates[i].position.x += data.teammates[i].speed.x * data.loopTime * 0.001;
			data.teammates[i].position.y += data.teammates[i].speed.y * data.loopTime * 0.001;

			// 距離・角度
			data.teammates[i].distance = muDistance(data.position, data.teammates[i].position);
			data.teammates[i].angle = muAngle(data.position, data.teammates[i].position, data.position.angle);

			// ボール情報
			data.teammates[i].ball.distance = data.teammates[i].ball.raw.distance;
			data.teammates[i].ball.angle = data.teammates[i].ball.raw.angle;

			// ボールが見える
			if (data.teammates[i].ball.distance > 0.0) {
				data.teammates[i].ball.position.x = data.teammates[i].position.x + data.teammates[i].ball.distance * cos(data.teammates[i].ball.angle + data.teammates[i].position.angle);
				data.teammates[i].ball.position.y = data.teammates[i].position.y + data.teammates[i].ball.distance * sin(data.teammates[i].ball.angle + data.teammates[i].position.angle);
			}
			// ボールが見えない
			else {
				// 現在のワールドモデルを元に情報を作成
				if (data.ball.distance > 0.0) {
					data.teammates[i].ball.position.x = data.ball.position.x;
					data.teammates[i].ball.position.y = data.ball.position.y;
					data.teammates[i].ball.distance = muDistance(data.teammates[i].position, data.teammates[i].ball.position);
					data.teammates[i].ball.angle = muAngle(data.teammates[i].position, data.teammates[i].ball.position, data.teammates[i].position.angle);
				}
			}

			// 障害物情報
			for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
				data.teammates[i].obstacles[j].distance = data.teammates[i].obstacles[j].raw.distance;
				data.teammates[i].obstacles[j].angle = data.teammates[i].obstacles[j].raw.angle;

				// 障害物が見える
				if (data.teammates[i].obstacles[j].distance > 0.0) {
					data.teammates[i].obstacles[j].position.x = data.teammates[i].position.x + data.teammates[i].obstacles[j].distance * cos(data.teammates[i].obstacles[j].angle + data.teammates[i].position.angle);
					data.teammates[i].obstacles[j].position.y = data.teammates[i].position.y + data.teammates[i].obstacles[j].distance * sin(data.teammates[i].obstacles[j].angle + data.teammates[i].position.angle);
					//printf("[%d][%d]obs = (%f, %f)\n", i, j, data.teammates[i].obstacles[j].position.x, data.teammates[i].obstacles[j].position.y);
				}
				// 障害物が見えない
				else {
					// 現在のワールドモデルを元に情報を作成
					if (data.obstacles[j].distance > 0.0) {
						data.teammates[i].obstacles[j].position.x = data.obstacles[j].position.x;
						data.teammates[i].obstacles[j].position.y = data.obstacles[j].position.y;
						data.teammates[i].obstacles[j].distance = muDistance(data.teammates[i].position, data.teammates[i].obstacles[j].position);
						data.teammates[i].obstacles[j].angle = muAngle(data.teammates[i].position, data.teammates[i].obstacles[j].position, data.teammates[i].position.angle);
					}
				}
			}

			// ゴール情報
			data.teammates[i].goal.position.x = data.goal.position.x;
			data.teammates[i].goal.position.y = data.goal.position.y;
			data.teammates[i].goal.distance = muDistance(data.teammates[i].position, data.teammates[i].goal.position);
			data.teammates[i].goal.angle = muAngle(data.teammates[i].position, data.teammates[i].goal.position, data.teammates[i].position.angle);
			data.teammates[i].myGoal.position.x = data.myGoal.position.x;
			data.teammates[i].myGoal.position.y = data.myGoal.position.y;
			data.teammates[i].myGoal.distance = muDistance(data.teammates[i].position, data.teammates[i].myGoal.position);
			data.teammates[i].myGoal.angle = muAngle(data.teammates[i].position, data.teammates[i].myGoal.position, data.teammates[i].position.angle);
		}
		// 死んでいる
		else data.teammates[i] = Teammate();
	}

	return 1;
}

// --------------------------------------------------------------------------
// Communication::send(データ)
// 送信
// 戻り値 成功:1 失敗:0
// --------------------------------------------------------------------------
int Communication::send(Data &data)
{
	static int num = 0;
	char buf[256];

#if COMM_SERVO_LINK
	// サーボ状態(ONで送信)
	//int servo = data.hardware.servo;
	static int servo = 0;
	if (data.hardware.servo_switch == 1){
		servo = 1;
	}
	else if (data.hardware.servo_switch == 0){
		servo = 0;

	}
#else
	int servo = 1;
#endif

	// 通信データ作成
	COMMDATA commdata;
	commdata.id = data.id;
	commdata.color = data.color;
	commdata.action = data.action;
	commdata.state = data.state;
	commdata.role = data.role;
	commdata.formation = data.formation;
	commdata.haveBall = data.haveBall;
	commdata.battery = data.battery;
	commdata.position.x = muFloat16((float32)data.position.x);
	commdata.position.y = muFloat16((float32)data.position.y);
	commdata.position.angle = muFloat16((float32)data.position.angle);
	commdata.position.confidence = muFloat16((float32)data.position.confidence);
	commdata.speed.x = muFloat16((float32)data.speed.x);
	commdata.speed.y = muFloat16((float32)data.speed.y);
	commdata.ball.angle = muFloat16((float32)data.ball.raw.angle);
	commdata.ball.distance = muFloat16((float32)data.ball.raw.distance);
	for (int i = 0; i < MAX_ROBOT_NUM; i++) commdata.orders[i] = data.orders[i];
	for (int i = 0; i < MAX_OBSTACLE_NUM; i++) {
		if (data.obstacles[i].fromTM == 0){
			commdata.obstacles[i].angle = muFloat16((float32)data.obstacles[i].raw.angle);
			commdata.obstacles[i].distance = muFloat16((float32)data.obstacles[i].raw.distance);
		}
	}

	// 送信
	switch (num) {
	case 0:
		// 旧Verで送信
		if (data.color == CYAN){
			sprintf(buf, "0,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
				data.id,
				data.action,
				data.state,
				(int)(data.ball.distance * 100), (int)(data.ball.angle * 100),
				(int)(data.goal.distance * 100), (int)(data.goal.angle * 100),
				(int)(data.myGoal.distance * 100), (int)(data.myGoal.angle * 100),
				(int)(data.position.x * 100), (int)(data.position.y * 100), (int)(data.position.angle * 100),
				data.role,
				data.haveBall,
				(int)(data.moveto_position.x * 100), (int)(data.moveto_position.y * 100), (int)(data.moveto_position.angle * 100),
				(int)(data.obstacles[0].distance * 100), (int)(data.obstacles[0].angle * 100));
		}
		else{
			sprintf(buf, "1,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
				data.id,
				data.action,
				data.state,
				(int)(data.ball.distance * 100), (int)(data.ball.angle * 100),
				(int)(data.goal.distance * 100), (int)(data.goal.angle * 100),
				(int)(data.myGoal.distance * 100), (int)(data.myGoal.angle * 100),
				(int)(data.position.x * 100), (int)(data.position.y * 100), (int)(data.position.angle * 100),
				data.role,
				data.haveBall,
				(int)(data.moveto_position.x * 100), (int)(data.moveto_position.y * 100), (int)(data.moveto_position.angle * 100),
				(int)(data.obstacles[0].distance * 100), (int)(data.obstacles[0].angle * 100));
		}

		sock.sendf(COCKPIT_ADDR1, buf);
		sock.sendf(COCKPIT_ADDR2, buf);
		//num++;
		break;
	case 1:
		if (servo) sock.send(P1_ADDR, &commdata, sizeof(COMMDATA));
		num++;
		break;
	case 2:
		if (servo) sock.send(P2_ADDR, &commdata, sizeof(COMMDATA));
		num++;
		break;
	case 3:
		if (servo) sock.send(P3_ADDR, &commdata, sizeof(COMMDATA));
		num++;
		break;
	case 4:
		if (servo) sock.send(P4_ADDR, &commdata, sizeof(COMMDATA));
		num++;
		break;
	case 5:
		if (servo) sock.send(P5_ADDR, &commdata, sizeof(COMMDATA));
		num++;
		break;
	case 6:
		if (servo) sock.send(P6_ADDR, &commdata, sizeof(COMMDATA));
		num++;
		break;
	default:
		num = 0;
		break;
	}

	return 1;
}

// --------------------------------------------------------------------------
// Communication::finalize(引数なし)
// 終了
// 戻り値 なし
// --------------------------------------------------------------------------
void Communication::finalize(void)
{
	// 終了
	if (strncmp(name, "RC", 2) == NULL) {
		int id = 0;
		sscanf(name, "RC%d", &id);
		sock.sendf(COCKPIT_ADDR1, "PC%d;-1\n", id);
		sock.sendf(COCKPIT_ADDR2, "PC%d;-1\n", id);
	}
	if (strncmp(name, "RM", 2) == NULL) {
		int id = 0;
		sscanf(name, "RM%d", &id);
		sock.sendf(COCKPIT_ADDR1, "PM%d;-1\n", id);
		sock.sendf(COCKPIT_ADDR2, "PM%d;-1\n", id);
	}

	// ソケットを閉じる
	sock.close();
}