#include "./behavior.h"

// --------------------------------------------------------------------------
// Behavior::avoid_without_ball(データ, 速度, 進行方向, 各速度)
// 障害物回避を行います
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::avoid_without_ball(Data &data, double &velocity, double &angle, double &omega)
{
    const double K1 = 0.5;  // 回避方向修正の強さ
    const double K2 = 0.7;  // 回避減速の強さ

    // 障害物が存在する
    if (data.obstacles[0].distance > 0.0) {
        // 進行方向に対する障害物の角度が一定以内
        if (data.obstacles[0].distance < data.speed.norm + 0.5 && muAngleDifference(angle, data.obstacles[0].angle) < M_PI/4.0) {
            // 角度
            double avoidAngle;
            if (angle > data.obstacles[0].angle) avoidAngle = muLimit2PI(angle + K1 / data.obstacles[0].distance);
            else                                 avoidAngle = muLimit2PI(angle - K1 / data.obstacles[0].distance);

            // 速度
            double avoidVelocity = velocity - velocity * K2 * muAngleDifference(avoidAngle, angle) / (M_PI/4.0);
            angle = avoidAngle;
            velocity = avoidVelocity;
        }
    }
}

// --------------------------------------------------------------------------
// Behavior::avoid_with_ball(データ, 速度, 進行方向, 各速度)
// 障害物回避を行います
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::avoid_with_ball(Data &data, double &velocity, double &angle, double &omega)
{
    const double K1 = 2.5;  // 回避方向修正の強さ
    // 障害物が存在する
    if (data.obstacles[0].distance > 0.0 && data.obstacles[0].distance < 3.0) {
        // 進行方向に対する障害物の角度が一定以内
        if (muAngleDifference(angle, data.obstacles[0].angle) < M_PI/4.0) {
            // 回避角度
            double avoidAngle;
            if (angle > data.obstacles[0].angle) avoidAngle = muLimit2PI(angle + K1 );
            else                                 avoidAngle = muLimit2PI(angle - K1 );
            
            // 角速度
            omega = avoidAngle;
            hardware.finger = FINGER_CLOSE;

            //// 進行方向
            //angle = -omega;
            //if (angle >  M_PI/3.0) angle =  M_PI/3.0;
            //if (angle < -M_PI/3.0) angle = -M_PI/3.0;
			
            // 敵とぶつかり合ったとき
            if (data.obstacles[0].distance < 0.6 && fabs(data.obstacles[0].angle) < M_PI/6.0) {
                double avoidAngle;
				if (angle > data.obstacles[0].angle) avoidAngle = muLimit2PI(data.obstacles[0].angle + K1);
				else                                 avoidAngle = muLimit2PI(data.obstacles[0].angle - K1);

                // 角速度
                omega = data.ball.angle;
                //omega = avoidAngle;
                //if (omega >  M_PI/3.0) omega =  M_PI/3.0;
                //if (omega < -M_PI/3.0) omega = -M_PI/3.0;

                // 進行方向
                //angle = -omega;
				angle = avoidAngle;
                if (angle >  M_PI) angle =  M_PI;
                if (angle < -M_PI) angle = -M_PI;

                // 速度
                velocity = 2.5;

                //omega = 0.0;
                //angle = 0.0;
                //velocity = fabs(muTansig(data.ball.angle));

                hardware.finger = FINGER_OPEN;
            }
        }
    }
}

// --------------------------------------------------------------------------
// Behavior::avoid(データ, 速度, 進行方向, 各速度)
// 障害物回避を行います
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::avoid(Data &data, double &velocity, double &angle, double &omega)
{
}