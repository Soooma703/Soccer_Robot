#include "./inplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::pass(データ)
// パスする
// 戻り値 (pass_flag)
// --------------------------------------------------------------------------
int Behavior::pass(Data &data)
{
	//パス目標
	Position target;
	double enemy_distance_min = 0.0;
	double goalAngle = muAngle(data.position, data.goal.position);
	static int count_pass = 0;
	static double sum_distance = 0.0;
	int pass_flag = 0;
	data.pass_state = 0;
	// 障害物近くにあるかな？
	int obs_flag = 0;
	int turnaroundball = 0;
	int dribble_flag = 1;

	enemy_distance_min = muDistance(data.position.x, data.position.y, data.enemy_x, data.enemy_y);

	// 敵が近い(5m以内)

	/*for (int i = 0; i < 3; i++)
	{
	//obs_distance  check!!
	if (data.obstacles[i].distance < obs_distance && data.obstacles[i].distance > 0.0  && !data.obstacles[i].teammate)
	{
	pass_flag = 1;
	}
	else{}
	}*/



	// haveballした位置から2m進んでいる時(3mドリブルできないルール対応)
	// 自己位置が飛ぶため、画像ベースからではなく時間で制御もしくはエンコーダで進んだ距離を考えるしかない
	/*
	if (CAN_DRIBBLE_DISTANCE < muDistance(data.ball.position.x, data.ball.position.y, data.haveball_position.x, data.haveball_position.y)){
	pass_flag = 1;
	}
	*/
	double drible_distance = data.odometry.velocity * (data.loopTime*0.001);
	sum_distance += drible_distance;
	//printf("\t\t\tsum_distance == %.2lf\n", sum_distance);

	if (CAN_DRIBBLE_DISTANCE < sum_distance)
	{
		//if (data.position.x < 4.0){
		//	pass_flag = 1;
		//}
		//else{

		//}                                    //ルールが甘かった時用
		pass_flag = 1;
	}



	if (pass_flag){
		// キッカー高さ変更
		//if (data.hardware.variablekicker.result == KICKER_LOOP || data.hardware.variablekicker.result == KICKER_MOVING)
		//data.hardware.variablekicker.height = KICKER_GROUNDER;

		// Beta, Gammaの情報
		Teammate beta, gamma;
		double beta_ang, gamma_ang;
		for (int i = 0; i < MAX_ROBOT_NUM; i++) {
			//beta, gammaが生きているのか確認
			if (data.teammates[i].available && data.teammates[i].role == Role::Beta)
			{
				beta = data.teammates[i];
				pass_flag = 2;
				beta_ang = muAngle(data.position, beta.position, data.position.angle);
			}
			else if (data.teammates[i].available && data.teammates[i].role == Role::Gamma)
			{
				gamma = data.teammates[i];
				gamma_ang = muAngle(data.position, gamma.position, data.position.angle);
				pass_flag = 3;
			}
		}

		target.x = data.pass_loc_x;
		target.y = data.pass_loc_y;

		//自分と目標地点との角度差
		target.angle = muAngle(data.position, target, data.position.angle);
		//printf("pass target angle :                      %f[deg]", target.angle * RAD_TO_DEG);

		if (pass_flag == 2)
		{
			if (beta.state == State::InPlay::SetReceive)
				turnaroundball = 1;

			//if (fabs(target.angle) < 10 * DEG_TO_RAD && fabs(data.speed.norm) < 1.0)
			if (fabs(target.angle) < 10 * DEG_TO_RAD)
			{
				// pass後に停止するためのstate
				data.pass_state = 1;
				data.state = State::InPlay::PassFinish;
				//距離に応じて威力変更(4mより遠いかどうか)
				//最初は変更しない
				if (muDistance(data.position.x, data.position.y, target.x, target.y) > PASS_POWER_THRESHOLD){
					hardware.kicker.power = KICKER_MID_POWER;
					sum_distance = 0.0;
				}
				else{
					hardware.kicker.power = KICKER_LOW_POWER;
					sum_distance = 0.0;
				}
			}
		}
		else if (pass_flag == 3)
		{
			if (gamma.state == State::InPlay::SetReceive)
				turnaroundball = 1;

			//if (fabs(target.angle) < 10 * DEG_TO_RAD && fabs(data.speed.norm) < 1.0)
			if (fabs(target.angle) < 10 * DEG_TO_RAD)
			{
				// pass後に停止するためのstate
				data.pass_state = 1;
				data.state = State::InPlay::PassFinish;
				//距離に応じて威力変更(4mより遠いかどうか)
				//最初は変更しない
				if (muDistance(data.position.x, data.position.y, target.x, target.y) > PASS_POWER_THRESHOLD){
					hardware.kicker.power = KICKER_MID_POWER;
					sum_distance = 0.0;
				}
				else{
					hardware.kicker.power = KICKER_LOW_POWER;
					sum_distance = 0.0;
				}
			}

		}
		else if (pass_flag == 1)
		{
			turnaroundball = 2;
			// pass後に停止するためのstate
			if (data.position.angle < goalAngle + (10.0*DEG_TO_RAD) && data.position.angle > goalAngle - (10.0*DEG_TO_RAD))
			{
				data.pass_state = 1;
				data.state = State::InPlay::PassFinish;
				//距離に応じて威力変更(4mより遠いかどうか)
				//最初は変更しない
				if (muDistance(data.position.x, data.position.y, target.x, target.y) > PASS_POWER_THRESHOLD){
					hardware.kicker.power = KICKER_MID_POWER;
					sum_distance = 0.0;
				}
				else{
					hardware.kicker.power = KICKER_LOW_POWER;
					sum_distance = 0.0;
				}
			}
		}
		else
		{
			turnaroundball = 0;
		}
	}
	else{
		// キッカー高さ変更
		//if (data.hardware.variablekicker.result == KICKER_GROUNDER || data.hardware.variablekicker.result == KICKER_MOVING)
		data.hardware.variablekicker.height = KICKER_VERY_LOW/*KICKER_HIGH*/;
	}

	// 速度指令
	if (turnaroundball == 1){
		turnAroundBall(data, data.position.angle + target.angle);
	}
	else if (turnaroundball == 2)
	{
		turnAroundBall(data, goalAngle);
	}
	else
	{

	}

	if (data.haveBall != 1)
	{
		sum_distance = 0.0;
	}

	return pass_flag;
}

