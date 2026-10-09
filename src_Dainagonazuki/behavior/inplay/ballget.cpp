#include "./inplay.h"
#include "../behavior.h"

#include "FingerMotorVelocity.h"

// --------------------------------------------------------------------------
// Behavior::ballGet(データ)
// ボールゲット
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::ballGet(Data &data)
{
	static int state;
	static double ball_last;
	double ballget_gain_x = 2.0, ballget_gain_y = 2.5;
	//double ballget_gain_x = 2.0, ballget_gain_y = 2.0;
	double velocity = 0.0, angle = 0.0, omega = 0.0;

	// 目標地点
	Position target;

	target.x = data.ball.position.x;
	target.y = data.ball.position.y;
	target.angle = muAngle(data.position, data.ball.position);


	// 回避フラグ
	//ボールに近いときに障害物無視
	int flag = 0;
	printf("ball get!!\n");
	
	////ボールゲット時の角速度の制限(offenceに入れた)
	data.ballget = 1;
	moveto_forballget(data, target, flag);
	if (data.haveBall)state = 0;

}

// --------------------------------------------------------------------------
// Behavior::ballGet_Side(データ)
// 回り込むボールゲット
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::ballGet_Side(Data &data)
{
	// ボール位置
	Position ball;

	const double t = 0.2;
	double k_speed = 0.1;
	ball.x = data.ball.position.x;
	ball.y = data.ball.position.y;
	double angle_ball = muAngle(data.position, ball);

	if (data.ball.speed.norm > 1.0){
		ball.x = data.ball.position.x + (data.ball.speed.x * t);
		ball.y = data.ball.position.y + (data.ball.speed.y * t);
	}
	else{
		ball.x = data.ball.position.x;
		ball.y = data.ball.position.y;
		k_speed = 0.0;
	}

	// 角度
	//double angle_ball = muAngle(data.position, ball);
	double angle_opp_goal = muAngle(data.position, data.goal.position);
	double angle_my_goal = muAngle(data.position, data.myGoal.position);

	// ゴールとボールの角度差
	double angle_diff = muAngleDifference(angle_opp_goal, angle_ball);

	// 基準位置
	double k = 0.5;
	//if (data.ball.distance < 1.0)k = 0.5;
	double x = 1.5 * k * angle_diff - (k_speed * data.ball.speed.norm);
	double y = 0.0;
	double angle = angle_opp_goal;

	// 目標位置を計算
	Position target;
	target.x = ball.x + x * cos(angle) - y * sin(angle);
	target.y = ball.y + x * sin(angle) + y * cos(angle);
	target.angle = angle_ball;

	// 目標位置を修正
	if (target.y > FIELD_WIDTH / 2.0 + 0.5) target.y = FIELD_WIDTH / 2.0 + 0.5;
	if (target.y < -FIELD_WIDTH / 2.0 - 0.5) target.y = -FIELD_WIDTH / 2.0 - 0.5;

	//  フィンガーは閉じておく
	hardware.finger = FINGER_CLOSE;

	// 回避フラグ
	//int flag = MOVE_AVOID_OBSTACLE|MOVE_AVOID_GOAL_AREA;
	int flag = MOVE_AVOID_GOAL_AREA;

	// 目標位置に移動
	moveto(data, target, flag);
}

// --------------------------------------------------------------------------
// Behavior::ballGet_Defence(データ)
// ボールゲット
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::ballGet_Defence(Data &data)
{
	// 予測ゲイン
	const double t = 0.0;

	// 目標地点
	Position target;
	target.x = data.ball.position.x + data.ball.speed.x * t;
	target.y = data.ball.position.y + data.ball.speed.y * t;
	target.angle = muAngle(data.position, data.ball.position);

	//  フィンガーは閉じておく
	hardware.finger = FINGER_CLOSE;

	// 回避フラグ
	int flag = MOVE_AVOID_PENALTY_AREA | MOVE_AVOID_GOAL_AREA | MOVE_AVOID_OUT_OF_FIELD;

	// 目標位置に移動
	moveto(data, target, flag);
}

