#include "./setplay.h"
#include "../behavior.h"

// --------------------------------------------------------------------------
// Behavior::dropBall(データ)
// ドロップボール
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::dropBall(Data &data)
{
    // 初期化
    if (data.state == State::Init) {
        data.state = State::SetPlay::NotReady;
        posStart = muGetTickCount();
    }
    // ポジショニング中
    else {
        // 時間経過を測る
        double now = muGetTickCount() - posStart;

        // 制限時間内
        if (now < SETPLAY_TIME_INFINITE) {
            // ボールが見える
			if (data.role == 0) {
				if (home(data)) data.state = State::SetPlay::Ready;
			}
            //if (data.ball.distance > 0.0) {
                // Alphaさん
		    else if (data.role == 1) {
                    // 基準位置を計算
                    double x = ALPHA_DROPBALL_X;
                    double y = ALPHA_DROPBALL_Y;
                    double angle = muAngle(data.position, data.goal.position);

                    // 目標位置を計算
                    double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                    double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                    double R = muAngle(data.position, data.ball.position);

                    // 目標位置に移動
                    if (moveto(data, X, Y, R, MOVE_AVOID_BALL|MOVE_AVOID_OBSTACLE|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD)) data.state = State::SetPlay::Ready;
                }
                // Betaさん
				else if (data.role == 2) {
                    // 基準位置を計算
                    double x = BETA_DROPBALL_X;
                    double y = (data.ball.position.y > 0.0) ? BETA_DROPBALL_Y : -BETA_DROPBALL_Y;
                    double angle = 0.0;

                    // 目標位置を計算
                    double X = data.ball.position.x + x * cos(angle) - y * sin(angle);
                    double Y = data.ball.position.y + x * sin(angle) + y * cos(angle);
                    double R = muAngle(data.position, data.ball.position);
                    if (X < -4.0) X = -4.0;

                    // 目標位置に移動
                    if (moveto(data, X, Y, R, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
                }
                //// Gammaさん
                //else if (data.role == Role::Gamma) {
                //    // 目標位置を計算
                //    double X = GAMMA_HOME_POSITION_X;
                //    double Y = GAMMA_HOME_POSITION_Y;
                //    double R = muAngle(data.position, data.ball.position);

                //    // Y座標調整
                //    if (data.ball.position.x < -3.0) {
                //        Y += data.ball.position.y;
                //        if (Y < 0.0) Y = 0.0;
                //    }

                //    // 目標位置に移動
                //    if (moveto(data, X, Y, R, MOVE_AVOID_OPP_SETPLAY)) data.state = State::SetPlay::Ready;
                //}
                //// Deltaさん
                //else if (data.role == Role::Delta) {
                //    // 目標位置を計算
                //    double X = DELTA_HOME_POSITION_X;
                //    double Y = DELTA_HOME_POSITION_Y;
                //    double R = muAngle(data.position, data.ball.position);

                //    // Y座標調整
                //    if (data.ball.position.x < -3.0) {
                //        Y += data.ball.position.y;
                //        if (Y > 0.0) Y = 0.0;
                //    }

                //    // 目標位置に移動
                //    if (moveto(data, X, Y, R, MOVE_AVOID_OPP_SETPLAY)) data.state = State::SetPlay::Ready;
                //}
                // その他のみなさん
                else {
                    // ホームポジションに戻る
                    if (home(data, MOVE_AVOID_MY_SETPLAY)) data.state = State::SetPlay::Ready;
                }
            //}
            // ボールが見えない
            //else {
            //    // ホームポジションに戻る
            //    if (home(data)) data.state = State::SetPlay::Ready;
            //}
        }
        // 時間切れで停止
        else stop();
    }
}