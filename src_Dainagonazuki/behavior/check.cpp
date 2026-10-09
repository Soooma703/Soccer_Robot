#include "./behavior.h"

// --------------------------------------------------------------------------
// Behavior::checkHaveBall(データ)
// ボールを持っているか？
// 戻り値 1:持っている 0:持っていない
// --------------------------------------------------------------------------
int Behavior::checkHaveBall(Data &data)
{
	// 閾値
	double threshold_distance = haveBall.distance;
	double threshold_angle = haveBall.angle;

	// ボールセンサーの値が落ち着かないのと、ボールがフィンガーに入った直後は
	// ボールが暴れて不安定なので、判定に少し時間をかける。
	// すぐにhaveBall判定を出すと、次の動作に入ったときにボールがフィンガーからこぼれてしまうことがある。
	const int range = 8; // 8の場合、40FPSなら過去100~200msの判定を積算して利用する。
	static int count = -range; // カウンタ。 -rangeから+rangeまでの値をとる

	int ret = 0; // 戻り値

	// ボール距離角度が閾値以下
#if USE_BALLSENSOR
	//改良後＿要実証実験
	int haveball_sensor_limit = 150; //100;

	if (data.ball.raw.distance > 0.0 && 
		data.ball.raw.distance < threshold_distance && 
		fabs(data.ball.raw.angle) < threshold_angle && 
		data.hardware.sensored_ball_distance < haveball_sensor_limit) {
		count += 1;
	}
	//改良前
	//int haveball_sensor_limit = 110; //100;
	/*if (data.ball.raw.distance > 0.0 &&
		data.ball.raw.distance < threshold_distance &&
		fabs(data.ball.raw.angle) < threshold_angle ||
		data.hardware.sensored_ball_distance < haveball_sensor_limit) {
		count += 1;
	}*/
	else {
		count -= 1;
	}
#else
	if (data.ball.raw.distance > 0.0 && 
		data.ball.raw.distance < threshold_distance && 
		fabs(data.ball.raw.angle) < threshold_angle) {
		count += 1;
	}
	else {
		count -= 1;
	}
#endif

	// countの値の範囲制限
	if (range < count) count = range;
	if (count < -range) count = -range;

	if (count > 0) ret = 1;

	return ret;
}

// --------------------------------------------------------------------------
// Behavior::checkNearestBall(データ)
// ボールに最も近いか?
// 戻り値 1:最も近い 0:遠い
// --------------------------------------------------------------------------
int Behavior::checkNearestBall(Data &data)
{
	// ボールが見える
	if (data.ball.distance > 0.0) {
		int nearest = 1;

		// 通信で比較
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			// 味方が生きている
			if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
				// 味方もボールが見える
				if (data.teammates[i].ball.distance > 0.0) {
					// ボール距離を比較
					if (data.ball.distance > data.teammates[i].ball.distance) return 0;
				}
			}
		}

		// ボールに最も近い
		return 1;
	}

	return 0;
}

// --------------------------------------------------------------------------
// Behavior::checkNearestMoveBall(データ)
// ボールに最も近いか?
// 戻り値 1:最も近い 0:遠い
// --------------------------------------------------------------------------
int Behavior::checkNearestMoveBall(Data &data)
{
	// 閾値
	const double threshold_velocity = 0.9;	//あんまりうごかない
	//const double threshold_velocity = 0.3;

	static double last_pos_x = 0.0;
	static double last_pos_y = 0.0;

	// タイマー
	static double last;


	// ボールが見えないよ
	if (data.ball.raw.distance > 0.0) {

		int nearest = 0;

		// 通信で比較
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			// 味方が生きている
			if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
				// 味方もボールが見える
				if (data.teammates[i].ball.distance > 0.0) {
					// ボール距離を比較
					if (data.ball.distance > data.teammates[i].ball.distance) nearest = 0;
					else nearest = 1;
				}
			}
		}

		// ボールに最も近い
		//nearest = 1;

		double move_distance = 0.0;

		move_distance = muDistance(data.position.x, data.position.y, last_pos_x, last_pos_y);


		// 速度のノルムが閾値以上 → ボールが動いている
		if (nearest){
			if (move_distance < 3.0)
			{
				if (!(data.ball.speed.norm > threshold_velocity)) {
					last = muGetTickCount();
				}
				// ボールが動いている
				if (muGetTickCount() - last > 500 && nearest) {
					last_pos_x = data.position.x;
					last_pos_y = data.position.y;
					return 1;
				}
			}
		}
	}
	else
	{
		last_pos_x = data.position.x;
		last_pos_y = data.position.y;
		return 0;
	}
}

// --------------------------------------------------------------------------
// Behavior::checkNearBall(データ)
// ボールに近いか?
// 戻り値 1:近い 0:遠い
// --------------------------------------------------------------------------
int Behavior::checkNearBall(Data &data)
{
	const double threshold = 0.7;

	// ボールが見える
	if (data.ball.distance > 0.0) {
		if (data.ball.distance < threshold) return 1;
	}

	return 0;
}

// --------------------------------------------------------------------------
// Behavior::checkMoveBall(データ)
// ボールが動いたか?
// 戻り値 ボールが動いた:1 動いてない:0
// --------------------------------------------------------------------------
int Behavior::checkMoveBall(Data &data)
{
	// 閾値
	const double threshold_velocity = 1.0;	//あんまりうごかない
	//const double threshold_velocity = 0.3;

	// タイマー
	static double last;


	// ボールが見えないよ
	if (data.ball.raw.distance > 0.0) {
		// 速度のノルムが閾値以上 → ボールが動いている
		if (!(data.ball.speed.norm > threshold_velocity)) {
			last = muGetTickCount();
		}
		// ボールが動いている
		if (muGetTickCount() - last > 500) {
			return 1;
		}
	}
	return 0;
}

// --------------------------------------------------------------------------
// Behavior::checkTeamHaveBall(データ)
// 味方がボールを持っているか?
// 戻り値 1:持っている 0:持っていない
// --------------------------------------------------------------------------
int Behavior::checkTeamHaveBall(Data &data)
{
	// ボールが見える
	if (data.ball.distance > 0.0) {
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
				// 仲間がボールを持っている
				if (data.teammates[i].haveBall) return 1;
			}
		}
	}

	return 0;
}

// --------------------------------------------------------------------------
// Behavior::checkTeamNearBall(データ)
// 味方がボールに近いか?
// 戻り値 1:近い 0:遠い
// --------------------------------------------------------------------------
int Behavior::checkTeamNearBall(Data &data, double threshold1, double threshold2)
{
	// ボールが見える
	if (data.ball.distance > 0.0) {
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
				// 仲間もボールが見える
				if (data.teammates[i].ball.distance > 0.0) {
					// エリアをチェック
					int in_area = (data.ball.distance < threshold1 || (data.ball.distance < threshold2 && data.ball.position.x > data.position.x));
					int team_in_area = (data.teammates[i].ball.distance < threshold1 || (data.teammates[i].ball.distance < threshold2 && data.teammates[i].ball.position.x > data.teammates[i].position.x));

					// 仲間だけエリア内
					if (!in_area && team_in_area) return 1;

					// 両方エリア内
					if (in_area && team_in_area) {
						//    if (data.ball.distance < threshold1 && data.teammates[i].ball.distance < threshold1) {
						//        if (data.role > data.teammates[i].role) return 1;
						//    }
						//    else {
						// 距離を比較
						if (data.ball.distance > data.teammates[i].ball.distance) return 1;
						//    }                        
					}
				}
			}
		}
	}

	return 0;
}


//original//

// --------------------------------------------------------------------------
// Behavior::checkTeamHaveBall_target(データ)
// 味方の誰がボールを持っているか?
// 戻り値 0>:position(例：FW) 0:持っていない
// --------------------------------------------------------------------------
//int Behavior::checkTeamHaveBall_target(Data &data)
//{
//	data.haveBall = checkHaveBall(data);
//	if (data.haveBall == 1){
//		return data.role;
//	}
//	else{
//		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
//			if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
//				if (data.teammates[i].haveBall) return data.teammates[i].role;
//			}
//		}
//	}
//	return 0;
//}
//// --------------------------------------------------------------------------
//// Behavior::checkTeamNearBall_target(データ)
//// ボールに一番近い味方は?
//// 戻り値 0>:一番近い味方のポジション（例：FW） 0:遠い
//// --------------------------------------------------------------------------
//int Behavior::checkTeamNearBall_target(Data &data)
//{
//	double ball_distance = 1000;
//	int ball_distance_min_role = 0;
//	for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) {
//		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie){
//			if (data.teammates[i].ball.distance > 0.0){
//				if (ball_distance >= data.teammates[i].ball.distance){
//					ball_distance = data.teammates[i].ball.distance;
//					ball_distance_min_role = data.teammates[i].role;
//				}
//			}
//
//		}
//	}
//	if (ball_distance > data.ball.distance && ball_distance >= 0.0){
//		ball_distance_min_role = data.role;
//	}
//	return ball_distance_min_role;
//}

// --------------------------------------------------------------------------
// Behavior::checkTeamHaveBall_target(データ)
// 味方の誰がボールを持っているか?
// 戻り値 0>:position(例：FW) 0:持っていない
// --------------------------------------------------------------------------
void Behavior::checkTeamHaveBall_target(Data &data)
{
	data.haveBall = checkHaveBall(data);
	data.team_haveball_id = 0;
	data.team_haveball_role = 0;
	

	if (data.haveBall == 1){
		data.team_haveball_role = data.role;
		data.team_haveball_id = data.id ;
	}
	else{
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].available && data.teammates[i].role != Role::Goalie) {
				if (data.teammates[i].haveBall) {
					data.team_haveball_role = data.teammates[i].role;
					data.team_haveball_id = data.teammates[i].id ;
				}
			}
		}
	}

}

// --------------------------------------------------------------------------
// Behavior::checkTeamNearBall_target(データ)
// ボールに一番近い味方は?　
// 戻り値 0>:ゴーリー以外の一番近い味方のポジション（例：FW） 0:遠い
// --------------------------------------------------------------------------
void Behavior::checkTeamNearBall_target(Data &data)
{
	double ball_distance = 1000;
	int ball_distance_min_role = 0;
	int temp_id = 0 ;
	
	data.team_nearestball_id = 0;
	data.team_nearestball_role = 0;

	for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) {
		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie){
			if (data.teammates[i].ball.raw.distance > 0.0){
				if (ball_distance >= data.teammates[i].ball.raw.distance){
					ball_distance = data.teammates[i].ball.raw.distance;
					ball_distance_min_role = data.teammates[i].role;
					temp_id = data.teammates[i].id;
					//printf("dissssssss %f\n", ball_distance);
				}
			}
		}
	}
	
	if (ball_distance > data.ball.raw.distance && data.ball.raw.distance > 0.0 && ball_distance >=0.0){
		ball_distance_min_role = data.role;
		temp_id = data.id;
	}
	
	data.team_nearestball_role = ball_distance_min_role;
	data.team_nearestball_id = temp_id;
}



// --------------------------------------------------------------------------
// Behavior::checkTeamNearBall_target(データ)
// ボールに二番目に近い味方は?
// 戻り値 0>:二番目に近い味方のポジション（例：FW） 0:遠い
// --------------------------------------------------------------------------
void Behavior::checkTeam2ndNearBall_target(Data &data)
{
	int alpha_role = 1000;
	int ball_distance_min_role = data.team_nearestball_role;
	int ball_distance_min_id = data.team_nearestball_id;
	int ball_distance_2ndnear_role = 0;
	int temp2_id = 0;


	if (ball_distance_min_role == 0){
		ball_distance_2ndnear_role = 0;
		temp2_id = 0;
	}
	else if (data.role == ball_distance_min_role){
		for (int i = 0; i < MAX_ROBOT_NUM - 1; i++){
			if (data.teammates[i].available && data.teammates[i].role != Role::Goalie){
				if (alpha_role >= data.teammates[i].role){
					alpha_role = data.teammates[i].role;
					ball_distance_2ndnear_role = data.teammates[i].role;
					temp2_id = data.teammates[i].id;
				}
			}
		}
	}
	else{
		for (int i = 0; i < MAX_ROBOT_NUM - 1; i++){
			if (data.teammates[i].available && data.teammates[i].role != Role::Goalie
				&& data.teammates[i].role != ball_distance_min_role){
				if (alpha_role >= data.teammates[i].role){
					alpha_role = data.teammates[i].role;
					ball_distance_2ndnear_role = data.teammates[i].role;
					temp2_id = data.teammates[i].id;
				}
			}
		}
		if (alpha_role >= data.role){
			ball_distance_2ndnear_role = data.role;
			temp2_id = data.id;
		}
	}

	data.team_nearestball2nd_role = ball_distance_2ndnear_role;
	data.team_nearestball2nd_id = temp2_id;

}



// --------------------------------------------------------------------------
// Behavior::check_loose_ball(データ)
// looseballの判定　checkTeamHaveBall_target,checkTeamNearBall_targetのあとに使ってね
// 戻り値：　1：自分たちのボール　0：敵のボール
// --------------------------------------------------------------------------
int Behavior::check_loose_ball(Data data)
{
	double d_ball_obs = 100;

	//	if (data.team_nearestball_role == 0){ //ball見えてない時
	//		return 0;
	//	}
	//	else{//見えているとき
	//		if (data.id == data.team_nearestball_id){
	//			for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
	//				if (data.obstacles[j].raw.distance > 0.0){ //obstacles[j]を対象にチェックしていく
	//					d_ball_obs = pow(data.obstacles[j].raw.distance, 2) + pow(data.ball.distance, 2) - 2 * data.obstacles[j].raw.distance * data.ball.distance * cos(fabs(muLimit2PI(data.ball.angle - data.obstacles[j].raw.angle)));
	//					if (data.ball.distance <= d_ball_obs) return 1;
	//				}
	//			}
	//		}
	//		else{
	//			for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
	//				if (data.teammates[data.team_nearestball_id].obstacles[j].raw.distance > 0.0){ //obstacles[j]を対象にチェックしていく
	//					d_ball_obs = pow(data.obstacles[j].raw.distance, 2) + pow(data.ball.distance, 2) - 2 * data.obstacles[j].raw.distance * data.ball.distance * cos(fabs(muLimit2PI(data.ball.angle - data.obstacles[j].raw.angle)));
	//					if (data.ball.distance <= d_ball_obs) return 1;
	//				}
	//			}
	//		}
	//	}
	//}

	//if (data.team_nearestball_role == 0){ //ball見えてない時
	//	return 0;
	//}
	//else{//見えているとき
	//	if (data.role == data.team_nearestball_role){
	//		for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
	//			if (data.obstacles[j].raw.distance > 0.0){ //obstacles[j]を対象にチェックしていく
	//				for (int i = 0; i < MAX_ROBOT_NUM; i++) {
	//					if (data.teammates[i].available && data.teammates[i].role != Role::Goalie && muDistance(data.obstacles[j].position, data.teammates[i].position) > 0.5){
	//						d_ball_obs = pow(data.obstacles[j].raw.distance, 2) + pow(data.ball.distance, 2) - 2 * data.obstacles[j].raw.distance * data.ball.distance * cos(fabs(muLimit2PI(data.ball.angle - data.obstacles[j].raw.angle)));
	//						if (data.ball.distance < d_ball_obs) return 1;
	//					}
	//				}
	//			}
	//		}
	//	}
	//	else{
	//		for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
	//			if (data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.distance > 0.0){
	//				//obstacles[j]を対象にチェックしていく
	//				for (int i = 0; i < MAX_ROBOT_NUM; i++) {
	//					if (data.teammates[i].available && data.teammates[i].role != Role::Goalie && muDistance(data.teammates[data.team_nearestball_id - 1].obstacles[j].position, data.teammates[i].position) > 0.5){
	//						d_ball_obs = pow(data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.distance, 2) + pow(data.teammates[data.team_nearestball_id - 1].ball.distance, 2) - 2 * data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.distance * data.teammates[data.team_nearestball_id - 1].ball.distance * cos(fabs(muLimit2PI(data.teammates[data.team_nearestball_id - 1].ball.angle - data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.angle)));
	//						if (data.teammates[data.team_nearestball_id - 1].ball.distance < d_ball_obs) return 1;
	//					}
	//				}
	//			}
	//		}
	//	}	
	//}

	if (data.team_nearestball_role == 0){ //ball見えてない時
		return 0;
	}
	else{//見えているとき
		if (data.role == data.team_nearestball_role){
			for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
				if (data.obstacles[j].raw.distance > 0.0){ //obstacles[j]を対象にチェックしていく
					for (int i = 0; i < MAX_ROBOT_NUM; i++) {
						if (data.teammates[i].available && data.teammates[i].role != Role::Goalie && muDistance(data.obstacles[j].position, data.teammates[i].position) < 0.5) continue;
						d_ball_obs = sqrt(pow(data.obstacles[j].raw.distance, 2) + pow(data.ball.distance, 2) - 2 * data.obstacles[j].raw.distance * data.ball.distance * cos(fabs(muLimit2PI(data.ball.angle - data.obstacles[j].raw.angle))));
						//printf("dis_b %3.2f ang_b %3.2f dis %3.2f ang %3.2f d %3.2f a %3.2f\n", data.ball.distance, data.ball.angle, data.obstacles[j].raw.distance, data.obstacles[j].raw.angle, d_ball_obs, fabs(muLimit2PI(data.ball.angle - data.obstacles[j].raw.angle)));
						if (data.ball.distance > d_ball_obs) return 0;
					}
				}
			}
		}
		else{
			for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
				//printf("%f\n", data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.angle);
				if (data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.distance > 0.0){
					//obstacles[j]を対象にチェックしていく
					for (int i = 0; i < MAX_ROBOT_NUM; i++) {
						if (data.teammates[i].available && data.teammates[i].role != Role::Goalie && muDistance(data.teammates[data.team_nearestball_id - 1].obstacles[j].position, data.teammates[i].position) < 0.5) continue;
						d_ball_obs = sqrt(pow(data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.distance, 2) + pow(data.teammates[data.team_nearestball_id - 1].ball.distance, 2)
							- 2 * data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.distance * data.teammates[data.team_nearestball_id - 1].ball.distance * cos(fabs(muLimit2PI(data.teammates[data.team_nearestball_id - 1].ball.angle - data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.angle))));
						//printf("dis_b %3.2f ang_b %3.2f dis %3.2f ang %3.2f d %3.2f a %3.2f\n", data.teammates[data.team_nearestball_id - 1].ball.distance, data.teammates[data.team_nearestball_id - 1].ball.angle, data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.distance, data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.angle, d_ball_obs, fabs(muLimit2PI(data.teammates[data.team_nearestball_id - 1].ball.angle - data.teammates[data.team_nearestball_id - 1].obstacles[j].raw.angle)));
						if (data.teammates[data.team_nearestball_id - 1].ball.distance > d_ball_obs) return 0;
					}
				}
			}
		}
	}
	return 1;
}



// --------------------------------------------------------------------------
// Behavior::check_check_shoot_line(データ)
// シュートコースがあるか
// 戻り値　2：右コースOK　1：左コースOK　0:不可能
// --------------------------------------------------------------------------
int Behavior::check_shoot_line(Data data)
{
	Position goal_Right(9.0, -1.0);
	Position goal_Left(9.0, 1.0);
	double a_l = 0.0, b_l = 0.0, c_l = 0.0;
	double a_r = 0.0, b_r = 0.0, c_r = 0.0;
	double d_l = 0.0, d_r = 0.0;
	int shoot_line_flag = 1;
	int shoot_line_left_flag = 1; //　0：左コースなし　1：左コースあり
	int shoot_line_right_flag = 1;//　0：右コースなし　1：右コースあり
	int shoot_flag = 0;

	a_l = -1.0 * (goal_Left.y - data.position.y) / (goal_Left.x - data.position.x);
	b_l = 1.0;
	c_l = (-1.0 * a_l * data.position.x) - data.position.y;
	a_r = -1.0 *(goal_Right.y - data.position.y) / (goal_Right.x - data.position.x);
	b_r = 1.0;
	c_r = (-1.0 * a_r * data.position.x) - data.position.y;

	for (int i = 0; i < MAX_OBSTACLE_NUM; i++) {
		//自分とゴールを結んだライン上にいる敵ロボットを対象にする
		if (fabs(muLimit2PI(muAngle(data.position, data.goal.position) - muAngle(data.position, data.obstacles[i].position))) <= SHOOT_LIMIT_OPP_ANGLE * DEG_TO_RAD){ /*&& data.obstacles[i].distance <= SHOOT_LIMIT_OPP_DISTANCE 3.0m以上の距離にいる敵は無視*/
			d_l = fabs(a_l*data.obstacles[i].position.x + b_l * data.obstacles[i].position.y + c_l) / (sqrt(pow(a_l, 2) + pow(b_l, 2)));
			d_r = fabs(a_r*data.obstacles[i].position.x + b_r * data.obstacles[i].position.y + c_r) / (sqrt(pow(a_r, 2) + pow(b_r, 2)));
			
			if (d_l < ROBOT_HALF_WIDTH){
				shoot_line_left_flag = 0; //左には打てない
			}
			if (d_r < ROBOT_HALF_WIDTH){
				shoot_line_right_flag = 0; //右には打てない
			}
		}
	}

	//シュートコースの判別
	if (shoot_line_left_flag == 0 && shoot_line_right_flag == 0){
		shoot_flag = 0;
	}
	else{
		//左のコースだけ打てる時
		if (shoot_line_left_flag == 1 && shoot_line_right_flag == 0){
			shoot_flag = 1;
		}
		//右のコースだけ打てる時
		else if (shoot_line_left_flag == 0 && shoot_line_right_flag == 1){
			shoot_flag = 2;
		}
		//両方打てる時は、遠い側のコース(far)を狙う
		else{
			if (data.position.y > 0.0){
				shoot_flag = 2;
			}
			else{
				shoot_flag = 1;
			}
		}
	}

	return shoot_flag;
}

// --------------------------------------------------------------------------
// Behavior::check_check_shoot_line(データ)
// シュートコースがあるか
// 戻り値 3:両コースOK　2：右コースOK　1：左コースOK　0:不可能
// --------------------------------------------------------------------------
double Behavior::check_shoot_probability(Data data, double distance, double angle)
{
	double E_d_max = 0.0, E_a_max = 0.0;
	double E_d = 0.0, E_a = 0.0;
	double b_d = 0.0, c_d = 0.0, b_a = 0.0, c_a = 0.0;
	double x1_d = 0.5;//4.0;
	double y1_d =  0.9;
	double x2_d = 4.0;//11.0;
	double y2_d =  0.0;

	double x1_a = 40.0 * DEG_TO_RAD;
	double y1_a = 0.9;
	double x2_a = 90.0 * DEG_TO_RAD;
	double y2_a = 0.0;
	
	if (distance <= LINERSHOOT_RANGE_DISTANCE_MAX && angle <= LINERSHOOT_RANGE_ANGLE_MAX){
		/*E_d_max = pow(LINERSHOOT_RANGE_DISTANCE_MAX, LINERSHOOT_RANGE_DISTANCE_MAX / LINERSHOOT_RANGE_DISTANCE);
		E_a_max = pow((LINERSHOOT_RANGE_ANGLE_MAX / 10.0), (LINERSHOOT_RANGE_ANGLE_MAX / 10.0) / (LINERSHOOT_RANGE_ANGLE / 10.0));
		E_d = pow(distance, distance / LINERSHOOT_RANGE_DISTANCE);
		E_a = pow((angle * RAD_TO_DEG / 10.0), (angle * RAD_TO_DEG / 10.0) / (LINERSHOOT_RANGE_ANGLE / 10.0));
		return ((E_d_max - E_d) / E_d_max) / 2.0 + ((E_a_max - E_a) / E_a_max) / 2.0;*/

		if (distance >= 0.0 && distance < 0.5/*4.0*/){
			E_d = 0.9;
		}
		else{
			b_d = (y2_d - y1_d) / (x2_d - x1_d); //直線の傾き(y2-y1)/(x2-x1)
			c_d = y1_d - b_d * x1_d;
			E_d = b_d * distance + c_d;
		}
		if (angle >= 0 * DEG_TO_RAD && angle < 40 * DEG_TO_RAD){
			E_a = 0.9;
		}
		else{
			b_a = (y2_a - y1_a) / (x2_a - x1_a); //直線の傾き(y2-y1)/(x2-x1)
			c_a = y1_a - b_a * x1_a;
			E_a = b_a * angle + c_a;
		}
		return E_d / 2.0 + E_a / 2.0;
	}
	else{
		return 0.0;
	}
}

// --------------------------------------------------------------------------
// Behavior::check_check_(データ)
// シュートコースがあるか
// 戻り値 3:両コースOK　2：右コースOK　1：左コースOK　0:不可能
// --------------------------------------------------------------------------
double Behavior::check_buildup_probability(Data data, double distance)
{
	double E_d = 0.0;
	double b_d = 0.0, c_d = 0.0, b_a = 0.0, c_a = 0.0;
	double x1_d = 1.0;
	double y1_d = 0.9;
	double x2_d = 3.0;//BUILDUP_RANGE_DISTANCE_MAX;
	double y2_d = 0.0;

	/*if (distance <= BUILDUP_RANGE_DISTANCE_MAX){
	E_buildup = 1 / exp(distance);
	return E_buildup;
	}
	else{
	return 0.0;
	}*/

	if (distance <= BUILDUP_RANGE_DISTANCE_MAX){
		if (distance >= 0.0 && distance < 1.0/*5.0*/){
			E_d = 0.9;
		}
		else{
			b_d = (y2_d - y1_d) / (x2_d - x1_d); //直線の傾き(y2-y1)/(x2-x1)
			c_d = y1_d - b_d * x1_d;
			E_d = b_d * distance + c_d;
		}
		//		printf("E_build = %f\n", E_buildup);
		return E_d;
	}
	else{
		return 0.0;
	}
}


// --------------------------------------------------------------------------
// Behavior::check_dribble_range(データ)
// ドリブ可能範囲か?
// 戻り値 1:ドリブル可能　 0:不可能
// --------------------------------------------------------------------------
int Behavior::check_dribble_range(Data data)
{
	static int last_haveball;
	if (last_haveball != data.haveBall && data.haveBall){
		// haveballした位置の保存
		haveball_position.x = data.ball.position.x;
		haveball_position.y = data.ball.position.y;
	}
	last_haveball = data.haveBall;

	

	if (muDistance(haveball_position,data.position) > DRIBLE_RANGGE){
		return 1;
	}
	else{
		return 0;
	}

}


// --------------------------------------------------------------------------
// Behavior::check_pass_received(データ)
// パスを受けたかを確認
// 戻り値なし
// --------------------------------------------------------------------------
int Behavior::check_pass_received(Data data)
{
	/*static int last_player, change_player_flag;
	if (now_player = ATTACKER && change_player_flag == 0){
		if (last_player == now_player && now_player == ATTACKER){
			data.attacker.pass_received = 1;
			change_player_flag = 1;
		}
	}
	if (now_player != ATTACKER && ){

	}

	last_player = data.haveBall;
	*/
	return 0;
}

// --------------------------------------------------------------------------
// Behavior::check_pass_available_id(データ)
// パスができる味方を探す
// 戻り値なし
// --------------------------------------------------------------------------
void Behavior::check_pass_available_id(Data data)
{
	double pass_limit_angle = 0.0;
	double opp_velocity = OPPROBOT_VELOCITY;
	double ball_pass_speed = BALL_PASS_SPEED;
	double pass_teammate_angle = 0.0;
	double pass_opp_angle = 0.0;

	//初期化は大元( attacker_model(data) )でやっています
	pass_limit_angle = 35*DEG_TO_RAD;
		//fabs(atan2(opp_velocity, ball_pass_speed));
	//pass可能かの判定
	for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) { //各ロボットをターゲットとして計算
		//パス領域に入っている敵いたらパスだせない

		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie){

			if (data.teammates[i].state == State::InPlay::NotReady) pass_available_id[i] = 0;

			pass_teammate_angle = muAngle(data.position, data.teammates[i].position);
			//パス領域に敵がいないかを見る
			for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
				//自分が見ている敵がパス領域にいたらパスできない（パスフラグを0）
				if (data.obstacles[j].raw.distance > 0.0 && muDistance(data.obstacles[j].position, data.teammates[i].position) > 0.6){
					pass_opp_angle = muAngle(data.position, data.obstacles[j].position);
					if (fabs(muLimit2PI(pass_teammate_angle - pass_opp_angle)) < pass_limit_angle){
						pass_available_id[i] = 0;
					}
				}
				//パスを出す見方が見ている敵がパス領域にいたらパスできない（パスフラグを0）
				//if (i == 4) printf("%d :::: %f\n", j, data.teammates[i].obstacles[j].raw.distance);
				//printf("%f\n", data.teammates[i].obstacles[j].raw.distance);

				if (data.teammates[i].obstacles[j].raw.distance > 0.0 && muDistance(data.position, data.teammates[i].obstacles[j].position) > 0.7){
					pass_opp_angle = muAngle(data.position, data.teammates[i].obstacles[j].position);
					//自分から見てpass_limit_angleに敵がいたらパスしない
					if (fabs(muLimit2PI(pass_teammate_angle - pass_opp_angle)) < pass_limit_angle){
						pass_available_id[i] = 0;
					}
				}
			}
		}
		else{
			pass_available_id[i] = 0;//ごーりもしくは利用できないろぼっとにはパスできない
		}
	}
	
}
//
//void Behavior::check_pass_available_id(Data data)
//{
//	double pass_limit_angle = 0.0;
//	double opp_velocity = OPPROBOT_VELOCITY;
//	double ball_pass_speed = BALL_PASS_SPEED;
//	double pass_teammate_angle = 0.0;
//	double pass_opp_angle = 0.0;
//
//	//初期化は大元( attacker_model(data) )でやっています
//	pass_limit_angle = 35 * DEG_TO_RAD;
//	//fabs(atan2(opp_velocity, ball_pass_speed));
//	//pass可能かの判定
//	for (int i = 0; i < MAX_ROBOT_NUM - 1; i++) { //各ロボットをターゲットとして計算
//		//パス領域に入っている敵いたらパスだせない
//
//		if (data.teammates[i].available && data.teammates[i].role != Role::Goalie){
//			pass_teammate_angle = muAngle(data.position, data.teammates[i].position);
//			//パス領域に敵がいないかを見る
//			for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
//				//自分が見ている敵がパス領域にいたらパスできない（パスフラグを0）
//				if (data.obstacles[j].raw.distance > 0.0 && muDistance(data.obstacles[j].position, data.teammates[i].position) > 0.6){
//					pass_opp_angle = muAngle(data.position, data.obstacles[j].position);
//					if (fabs(muLimit2PI(pass_teammate_angle - pass_opp_angle)) < pass_limit_angle){
//						pass_available_id[i] = 0;
//					}
//				}
//				//パスを出す見方が見ている敵がパス領域にいたらパスできない（パスフラグを0）
//				//if (i == 4) printf("%d :::: %f\n", j, data.teammates[i].obstacles[j].raw.distance);
//				//printf("%f\n", data.teammates[i].obstacles[j].raw.distance);
//
//				if (data.teammates[i].obstacles[j].raw.distance > 0.0 && muDistance(data.position, data.teammates[i].obstacles[j].position) > 0.7){
//					pass_opp_angle = muAngle(data.position, data.teammates[i].obstacles[j].position);
//					//自分から見てpass_limit_angleに敵がいたらパスしない
//					if (fabs(muLimit2PI(pass_teammate_angle - pass_opp_angle)) < pass_limit_angle){
//						pass_available_id[i] = 0;
//					}
//				}
//
//			}
//		}
//		else{
//			pass_available_id[i] = 0;//ごーりもしくは利用できないろぼっとにはパスできない
//		}
//	}
//
//}


void Behavior::check_player(Data data, int now_player){
	static int last_player;

	if (last_player != now_player){
		last_player = now_player;
		last_player = now_player;
	}
	now_player = now_player;
}


// --------------------------------------------------------------------------
// Behavior::check_plusMoveBall(データ)
// ballが自分から離れていくことを知るための関数
// 戻り値 1:離れている 0:離れてない
// --------------------------------------------------------------------------
int Behavior::check_plusMoveBall(Data &data)
{

	static int moveball_flag;
	static double last_time;
	double now_time = 0.0;
	static double last_ball;

	switch (moveball_flag){
	case 0:

		last_time = muGetTickCount();
		last_ball = data.ball.raw.distance;
		moveball_flag = 1;

		break;
	case 1:
		now_time = muGetTickCount();
		if (now_time - last_time >600){
			moveball_flag = 0;
			if (last_ball - data.ball.raw.distance  < 0.0 && fabs(last_ball - data.ball.raw.distance) > 0.25){
				return 1;
			}
		}

		break;
	default:
		moveball_flag = 0;
		break;
	}
	return 0;
}


// --------------------------------------------------------------------------
// Behavior::checkNearestMoveBall(データ)
// ボールに最も近いか?
// 戻り値 1:最も近い 0:遠い
// --------------------------------------------------------------------------
int Behavior::check_touchBall(Data &data)
{
	// 閾値
	const double th_distance = 0.5;
	const double th_angle = 45 * DEG_TO_RAD;

	if (data.ball.raw.distance > 0.0){
		if (data.ball.raw.distance < th_distance && fabs(data.ball.angle) < th_angle) return 1;
	}
	return 0;
}

