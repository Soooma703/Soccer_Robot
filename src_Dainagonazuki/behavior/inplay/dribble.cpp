#include "./inplay.h"
#include "../behavior.h"



/*
//ボール中心での旋回動作_Chikushi(20170323)
if (muAngleDifference(data.position.angle, targetAngle) >(M_PI / 5.0)){
data.O_state = OffenceState::dribble_turn;
velocity = 0.5;
omega = 1.5;

if (data.position.y > 0.0){
turnAroundBall(data, targetAngle - data.position.angle);
}
else if (data.position.y <= 0.0){
turnAroundBall(data, targetAngle + data.position.angle);
}

}
*/
//printf("goalmuangle = %lf\n", goalAngle);

//minami20170611 旋回動作
/*
double cul_diff_angle = muLimit2PI(goalAngle - data.position.angle);
if (muAngleDifference(data.position.angle, goalAngle) > fabs(M_PI / 8.0)){// fabs(goalangle - myangle)
	data.O_state = OffenceState::dribble_turn;

	if (0 <= cul_diff_angle && cul_diff_angle <= M_PI){
		turnAroundBall_for_pass(data, cul_diff_angle);

	}
	else if (-M_PI < cul_diff_angle && cul_diff_angle < 0){ //
		turnAroundBall_for_pass(data, cul_diff_angle);
		printf("angle_1 =%lf\n ", cul_diff_angle);
	}
}
*/
// --------------------------------------------------------------------------
// Behavior::dribble(データ)//0717aoyama
// ドリブルする
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::dribble(Data &data)
{
	static double sum_distance = 0.0;
	static int  shoot_flag = 0;

	//デッドレコニング
	double drible_distance = data.odometry.velocity * (data.loopTime*0.001);
	sum_distance += drible_distance;
	printf("[%s:%d]sum_distance = %lf\n", __FUNCTION__, __LINE__, sum_distance);

	if (CAN_DRIBBLE_DISTANCE > sum_distance){
		shoot_flag = 1;
	}
	else{
		shoot_flag = 2;
	}

	printf("shoot_flag = %d\n", shoot_flag);
	int go_to_goal = 0;
	double velocity = 0.0, angle = 0.0, omega = 0.0;
	int obs_flag = 0;   //障害物のフラグ
	double targetAngle = muAngle(data.position, data.goal.position); // 目標角度
	double goalAngle = muAngle(data.position, data.myGoal.position); //自分のゴールまでの距離
	int moveto_flag = 0;

	//moveto 関数用フラッグの設定
	if (data.ball.distance < 2.5)	moveto_flag = MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;
	else							moveto_flag = MOVE_AVOID_OBSTACLE | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

	//目標速度
	velocity = 1.5;

	// 差分
	omega = muLimit2PI(targetAngle - data.position.angle);
	double sub = omega;

	// PD制御
	static double last = 0.0;
	const double P = 1.0, D = 0.05;//p=20.0d20

	omega = P * sub + D * (sub - last);
	last = sub;

	// 角速度制限
	if (omega > MAX_OMEGA) omega = MAX_OMEGA;
	if (omega < -MAX_OMEGA) omega = -MAX_OMEGA;


	if (shoot_flag == 1){

		////ボール中心での旋回動作_Chikushi(20170323)
		//if (muAngleDifference(data.position.angle, targetAngle) >(M_PI / 5.0)){
		//	velocity = 0.5;
		//	omega = 1.5;

		//	if (data.position.y > 0.0){
		//		turnAroundBall(data, targetAngle - data.position.angle);
		//	}
		//	else{
		//		turnAroundBall(data, targetAngle + data.position.angle);
		//	}

		//}

		double distance[7];
		for (int i = 0; i < 7; i++){
			distance[i] = muDistance(data.position.x, data.position.y, shootpoints[i].x, shootpoints[i].y);

		}

		double tmp1;
		Shootpoint_t tmp2;
		for (int i = 0; i < 7; i++){
			for (int j = i + 1; j < 7; ++j){
				if (distance[i] > distance[j]){
					tmp1 = distance[i];
					distance[i] = distance[j];
					distance[j] = tmp1;
					tmp2 = shootpoints[i];
					shootpoints[i] = shootpoints[j];
					shootpoints[j] = tmp2;
				}
			}
		}

		//moekotest20190910
		shootpoints[0].x = data.position.x;
		shootpoints[0].y = data.position.y;
		shootpoints[0].angle = data.position.angle;
		shootpoints[0].power = KICKER_MAX_POWER;
		shootpoints[0].height = KICKER_MAX_HIGH;

		
		double  target_x, target_y, targetAngle;
		target_x = shootpoints[0].x;
		target_y = shootpoints[0].y;
		targetAngle = muAngle(data.position,data.goal.position);
		data.hardware.variablekicker.height = shootpoints[0].height;

		if (moveto(data, target_x, target_y, targetAngle, moveto_flag)){
			FINGER_OPEN;
			hardware.kicker.power = shootpoints[0].power;
			sum_distance = 0.0;
			shoot_flag = 0;
		}
		else{
		}
	}
	else{   //shoot_flag == 2

		// ボールが相手側半分にある
		// シュート角度を計算
		const double width = 2.0;// 2.0;// 0.9;//ゴール幅??小さいと敷居きつめ (width = ゴールの幅)
		double angle1 = muAngle(data.position.x, data.position.y, data.goal.position.x, data.goal.position.y + width / 2.0 - 0);
		double angle2 = muAngle(data.position.x, data.position.y, data.goal.position.x, data.goal.position.y - width / 2.0 + 0);

		if (angle2 < data.position.angle && data.position.angle < angle1 && (muDistance(data.position, data.goal.position) < 10.0)){
			data.hardware.variablekicker.height = KICKER_MAX_HIGH;
			hardware.kicker.power = KICKER_MAX_POWER;
			sum_distance = 0.0;
			shoot_flag = 0;
		}
		else{
			moveto(data, data.position.x, data.position.y, targetAngle, moveto_flag);
			move(0.0, targetAngle, 2.0);
		}
	}
}


// --------------------------------------------------------------------------
// Behavior::dribble_for_pass(データ)
// ドリブルする
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::dribble_for_pass(Data &data)
{
	//パス目標
	Position target;
	double velocity, angle, omega, d;
	double goalAngle = muAngle(data.position, data.goal.position);
	static int count_pass = 0;
	int pass_flag = 0;
	data.pass_state = 0;
	// 障害物近くにあるかな？
	int obs_flag = 0;
	double K1 = 5.0;  // 回避方向修正の強さ
	// 
	int turnarouundball = 0;

	// 角速度
	omega = 1.3 * data.goal.angle;

	// 速度
	velocity = 1.0;

	d = muDistance(data.position.x, data.position.y, data.enemy_x, data.enemy_y);

	// 敵が近い(5m以内)
	if (data.obstacles[0].distance > 0.0 && data.obstacles[0].distance - data.obstacles[0].speed.norm < obs_distance && !data.obstacles[0].teammate) {
		pass_flag = 0;		
		//pass_flag = 1;
	}
	else if (data.obstacles[1].distance > 0.0 && data.obstacles[1].distance - data.obstacles[1].speed.norm < obs_distance && !data.obstacles[1].teammate) {
		pass_flag = 0;
		//pass_flag = 1;
	}
	else if (data.obstacles[2].distance > 0.0 && data.obstacles[2].distance - data.obstacles[2].speed.norm < obs_distance && !data.obstacles[2].teammate) {
		pass_flag = 0;
		//pass_flag = 1;
	}
	// haveballした位置から2m進んでいる時(3mドリブルできないルール対応)
	else if (CAN_DRIBBLE_DISTANCE < muDistance(data.ball.position.x, data.ball.position.y, data.haveball_position.x, data.haveball_position.y)){
		pass_flag = 1;
	}
	// センタリングする位置
	else if (fabs(goalAngle) >  2 * M_PI / 5/*M_PI / 3*/){
		pass_flag = 1;
	}
	else    pass_flag = 0;

	if (pass_flag == 1){
		// キッカー高さ変更
		//if (data.hardware.variablekicker.result == KICKER_LOOP || data.hardware.variablekicker.result == KICKER_MOVING)
		//data.hardware.variablekicker.height = KICKER_GROUNDER;

		velocity = 0.9;

		// Betaの情報
		Teammate beta;
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			//betaが生きているのか確認
			if (data.teammates[i].available && data.teammates[i].role == Role::Beta) beta = data.teammates[i];
		}
		// Gammaの情報
		Teammate gamma;
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			if (data.teammates[i].available && data.teammates[i].role == Role::Gamma) gamma = data.teammates[i];
		}
		double beta_ang = muAngle(data.position, beta.position, data.position.angle);
		double gamma_ang = muAngle(data.position, gamma.position, data.position.angle);

		target.x = data.pass_loc_x;
		target.y = data.pass_loc_y;

		//自分と目標地点との角度差
		target.angle = muAngle(data.position, target, data.position.angle);
		omega = 1.7 * target.angle;
		//printf("pass target angle :                      %f[deg]", target.angle * RAD_TO_DEG);

		//自分の向いている方向がbetaか、gammaに近い時(パスできそうな方向に向いている)
		if ((fabs(beta_ang) < 50 * DEG_TO_RAD && beta.available) || (fabs(gamma_ang) < 50 * DEG_TO_RAD && gamma.available)){
			// 角度の偏差が範囲deg以内の時にパス,パス地点が自分コートの深くない時にパス(なるべく前に進むため)
			if (fabs(target.angle) < passtarget_ang * DEG_TO_RAD && target.x > -5.0) {
				if (beta.state == State::InPlay::SetReceive || gamma.state == State::InPlay::SetReceive){
					// 止まってパス角度微調整
					//stop();
					//turnAroundBall(data, target.angle);
					turnarouundball = 1;
					if (fabs(target.angle) < 10 * DEG_TO_RAD && fabs(data.speed.norm) < 1.0) count_pass++;
					// 自分コート側でバックパスはしない
					if (data.position.x < 3.0 && fabs(data.position.angle) > 90 * DEG_TO_RAD){
						count_pass = 0;
					}
					if (count_pass > 0){
						// pass後に停止するためのstate
						data.pass_state = 1;
						data.state = State::InPlay::PassFinish;
						//距離に応じて威力変更(4mより遠いかどうか)
						//最初は変更しない
						if (muDistance(data.position.x, data.position.y, target.x, target.y) > PASS_POWER_THRESHOLD){
							//hardware.kicker.power = KICKER_LOW_POWER;
							hardware.kicker.power = KICKER_MAX_POWER;
						}
						else{
							//hardware.kicker.power = KICKER_MIN_POWER;
							hardware.kicker.power = KICKER_HIGH_POWER;
						}
					}
				}
				else count_pass = 0; turnarouundball = 0;
			}
			else	count_pass = 0; turnarouundball = 0;
		}
		else		count_pass = 0; turnarouundball = 0;
	}
	else{
		// キッカー高さ変更
		//if (data.hardware.variablekicker.result == KICKER_GROUNDER || data.hardware.variablekicker.result == KICKER_MOVING)
		data.hardware.variablekicker.height = KICKER_LOW/*KICKER_HIGH*/;

		velocity = 1.5;
		//パスしない時の移動目標
		Position target;
		// ゴールまでの角度
		target.angle = muAngle(data.position, data.goal.position);

		// 障害物回避
		// 障害物が存在する
		for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
			if (data.obstacles[j].distance > 0.0 && !data.obstacles[j].teammate) {
				// 目標位置と障害物との距離
				double distance = muDistance(data.obstacles[j].position.x, data.obstacles[j].position.y, data.position.x, data.position.y);
				// 距離判定
				if (distance < 2.0) {
					obs_flag = 1;
				}
			}
		}
		if (obs_flag == 1){
			if (data.obstacles[0].distance > 0.0) {
				if (muAngleDifference(angle, data.obstacles[0].angle) < M_PI / 3.0) {
					double avoidAngle;
					if (angle > data.obstacles[0].angle) avoidAngle = muLimit2PI(angle + K1 / data.obstacles[0].distance);
					else                                 avoidAngle = muLimit2PI(angle - K1 / data.obstacles[0].distance);
					//angle = avoidAngle;
					angle = 0;
					target.angle = avoidAngle;
				}
			}
		}
		omega = muLimit2PI(target.angle - data.position.angle);
	}

	// 角速度の上限
	// 進行方向
	velocity = 0.5;
	if (data.position.y>0.0){
		angle = -M_PI / 2;
		omega = velocity / 0.2;
	}
	else{
		angle = M_PI / 2;
		omega = -velocity / 0.2;
	}

	/*if (omega > M_PI / 2.5){
		angle = -M_PI / 2.5;
		omega = M_PI / 2.5;
		velocity = 1.0;
	}
	else if (omega < -M_PI / 2.5){
		angle = M_PI / 2.5;
		omega = -M_PI / 2.5;
	}*/

	// 速度指令
	if (turnarouundball){
		turnAroundBall(data, data.position.angle + target.angle);
	}
	else
		move(velocity, angle, omega);
}

//// --------------------------------------------------------------------------
//// Behavior::finger_open_close(開閉までの時間)
//// フィンガーを開閉させる
//// 戻り値 なし
//// --------------------------------------------------------------------------
//void Behavior::finger_open_close(double t, double duty)
//{
//    static int mode = 0;
//    static double last1 = muGetTickCount(), last2 = muGetTickCount();
//
//    if (mode == 0) {
//        double t1 = t * duty;
//        if (muGetTickCount() - last1 > t1) {
//            mode = 1;
//            last2 = muGetTickCount();
//        }
//        if (t1 > 300) hardware.finger = FINGER_OPEN;
//    }
//    else {
//        double t2 = t * (1.0 - duty);
//        if (muGetTickCount() - last2 > t2) {
//            mode = 0;
//            last1 = muGetTickCount();
//        }
//        if (t2 > 300) hardware.finger = FINGER_CLOSE;
//    }
//}

//// --------------------------------------------------------------------------
//// Behavior::finger_open_close(開閉までの時間)
//// フィンガーを開閉させる
//// 戻り値 なし
//// --------------------------------------------------------------------------
void Behavior::dribble_experience(Data &data)
{

	double angle = -1.5;
	Position goalposi_far;
	double goal_offset = 0.3;
	goalposi_far.x = FIELD_HEIGHT / 2.0;

	//goalposi_far.y = (data.position.y > 0) ? (-GOAL_WIDTH / 2 + goal_offset) : (GOAL_WIDTH / 2 - goal_offset + 0.5);

	goalposi_far.y = (data.position.y > 0) ? (-GOAL_WIDTH / 2 + goal_offset) : (GOAL_WIDTH / 2 - goal_offset + 1.0);

	double goalAngle_ex = muAngle(data.position, goalposi_far);

	static double dribble_firstTime;
	static int t_flag;
	data.hardware.variablekicker.height = KICKER_VERY_HIGH;

	//if (moveto(data, 4.16, -1.3, goalAngle_ex,0)){
	/*
	if (moveto(data, 6.00, -3.0, goalAngle_ex, 0)){
	//	turnAroundBall_for_pass(data, data.passdeg.raw.angle);
		if (t_flag == 0){
			dribble_firstTime = muGetTickCount();
			t_flag++;
		}

		if (muGetTickCount() - dribble_firstTime > 3000)
		{

			data.O_state = OffenceState::dribble_height4;
			data.hardware.variablekicker.height = KICKER_LOW;
			data.O_state = OffenceState::dribble_shoot;
			hardware.kicker.power = KICKER_MAX_POWER;
			t_flag = 0;
		}

	}
	*/
	if (moveto(data, 6.00, -3.0, 0/*goalAngle_ex*/, 0)){
		//	turnAroundBall_for_pass(data, data.passdeg.raw.angle);
		if (t_flag == 0){
			dribble_firstTime = muGetTickCount();
			t_flag++;
		}
	}
	if (t_flag == 1){
		t_flag = 0;
		stop();
	}
	/*
	if (t_flag == 0){
	dribble_firstTime = muGetTickCount();
	t_flag++;
	}

	if (muGetTickCount() - dribble_firstTime < 5000)
	{

	data.O_state = OffenceState::dribble_height4;
	data.hardware.variablekicker.height = KICKER_LOW;
	data.O_state = OffenceState::dribble_shoot;
	hardware.kicker.power = KICKER_MAX_POWER;

	}
	*/


}



/*
	double angle = -1.5;
	Position goalposi_far;
	double goal_offset = 0.3;
	goalposi_far.x = FIELD_HEIGHT / 2.0;
	static int state;
	//goalposi_far.y = (data.position.y > 0) ? (-GOAL_WIDTH / 2 + goal_offset) : (GOAL_WIDTH / 2 - goal_offset + 0.5);

	goalposi_far.y = (data.position.y > 0) ? (-GOAL_WIDTH / 2 + goal_offset) : (GOAL_WIDTH / 2 - goal_offset + 1.0);

	double goalAngle_ex = muAngle(data.position, goalposi_far);

	static double dribble_firstTime;
	static int t_flag;
	
	if (state == 0) {
		if (moveto(data, 5.00, -3.0, goalAngle_ex, 0))state++;

	}
	else if (state == 1){
		turnAroundBall_for_pass(data, data.passdeg.raw.angle);
		// 時間経過を測る
		if (t_flag == 0){
			data.O_state = OffenceState::dribble_height4;
			data.hardware.variablekicker.height = KICKER_VERY_HIGH;

			dribble_firstTime = muGetTickCount();
			t_flag++;
		}

		if (muGetTickCount() - dribble_firstTime > 5000)
		{

			data.O_state = OffenceState::dribble_height4;
			data.hardware.variablekicker.height = KICKER_LOW;
			data.O_state = OffenceState::dribble_shoot;
			hardware.kicker.power = KICKER_MAX_POWER;
			t_flag = 0;
			state == 2;

		}
	}
	else state == 0;
*/


