#include ".\inplay.h"
#include "..\behavior.h"

#define BALL_IN_UP_CORNER 1
#define BALL_IN_DOWN_CORNER 2

// --------------------------------------------------------------------------
// Behavior::defence(データ)
// DF(ディフェンス)の行動
// 戻り値 なし
// --------------------------------------------------------------------------
void Behavior::defence(Data &data)
{
    int num = 0;

    // 仲間（自分以外）を数える
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        if (data.teammates[i].role != Role::Goalie && data.teammates[i].available) num++;
    }

    // ボールが見えない
    if (data.ball.distance < 0.0) {
        // とりあえずホームポジションに戻る
        home(data);
    }
    // ボール見えた
    else {
        int ball_is_free = 0;
        int ball_in_corner = 0; // LIN
        // ボールが自軍側フィールドにある
        
        if (data.ball.position.x < -1.0) {
        double th1 = 1.0, th2 = 2.0;
#if DEFENSE_BEHAVIOR == 1 || DEFENSE_BEHAVIOR == 2
            // LIN: if the ball is in the corners, specific behavior and we  
            // make the ball area larger
            ball_in_corner = 0; // 0 if no, 1 if up and 2 if down
            if(data.ball.position.x < -FIELD_HEIGHT/3 && abs(data.ball.position.y) > PENALTY_AREA_WIDTH/2){
                ball_in_corner = (data.ball.position.y > 0) ? BALL_IN_UP_CORNER : BALL_IN_DOWN_CORNER;
                th1 = 5.0;
                th2 = 5.0;
                if(checkNearestBall(data)){
                    ball_is_free = 1;
                }
            }
            else{
                ball_in_corner = 0;
                th1 = 1.0;
                th2 = 2.0;
            }
            // 周りに味方がいない
            if (!checkTeamNearBall(data, th1, th2)) {
                //自分が一番近い
                ball_is_free = 1;
            }
#elif DEFENSE_BEHAVIOR == 3 || DEFENSE_BEHAVIOR == 4
            // LIN: if the ball is in the corners, specific behavior and we  
            // make the ball area larger
            ball_in_corner = 0; // 0 if no, 1 if up and 2 if down
            // LIN: if there is only 2 other players, the specific behabior should be restrain
            // to the small corner zone only. Even if the defence robot is the nearest to the ball
            // he should make defence its priority
            if(num ==2){
                if(data.ball.position.x < -FIELD_HEIGHT/3 && abs(data.ball.position.y) > (FIELD_WIDTH-3)/2){
                    ball_in_corner = (data.ball.position.y > 0) ? BALL_IN_UP_CORNER : BALL_IN_DOWN_CORNER;
                    th1 = 8;
                    th2 = 8;
                }
                else if (data.ball.position.x < -FIELD_HEIGHT/4 && abs(data.ball.position.y) > PENALTY_AREA_WIDTH/2){
                    ball_in_corner = (data.ball.position.y > 0) ? BALL_IN_UP_CORNER : BALL_IN_DOWN_CORNER;
                    th1 = 3;
                    th2 = 3;
                }
                else{
                    ball_in_corner = 0;
                    th1 = 1.0;
                    th2 = 2.0;
                }
                // 周りに味方がいない
                if (!checkTeamNearBall(data, th1, th2)) {
                    //自分が一番近い
                    ball_is_free = 1;
                }
            }
            else{ // else there will
                if(data.ball.position.x < -FIELD_HEIGHT/3 && abs(data.ball.position.y) > (FIELD_WIDTH-3)/2){
                    ball_in_corner = (data.ball.position.y > 0) ? BALL_IN_UP_CORNER : BALL_IN_DOWN_CORNER;
                    th1 = 8;
                    th2 = 8;
                    if(checkNearestBall(data)){
                        ball_is_free = 1;
                    }
                }
                else if (data.ball.position.x < -FIELD_HEIGHT/4 && abs(data.ball.position.y) > PENALTY_AREA_WIDTH/2){
                    ball_in_corner = (data.ball.position.y > 0) ? BALL_IN_UP_CORNER : BALL_IN_DOWN_CORNER;
                    th1 = 4;
                    th2 = 4;
                    if(checkNearestBall(data)){
                        ball_is_free = 1;
                    }
                }
                else{
                    ball_in_corner = 0;
                    th1 = 1.0;
                    th2 = 2.0;
                }
                // 周りに味方がいない
                if (!checkTeamNearBall(data, th1, th2)) {
                    //自分が一番近い
                    ball_is_free = 1;
                }
            }
#elif DEFENSE_BEHAVIOR == 5
            // LIN: if the ball is in the corners, specific behavior and we  
            // make the ball area larger
            ball_in_corner = 0; // 0 if no, 1 if up and 2 if down
            if(data.ball.position.x < -FIELD_HEIGHT/3 && abs(data.ball.position.y) > PENALTY_AREA_WIDTH/2){
                ball_in_corner = (data.ball.position.y > 0) ? BALL_IN_UP_CORNER : BALL_IN_DOWN_CORNER;
                th1 = 1.0;
                th2 = 2.0;
            }
            // 周りに味方がいない
            if (!checkTeamNearBall(data, th1, th2)) {
                //自分が一番近い
                ball_is_free = 1;
            }
#else
            // 周りに味方がいない
            if (!checkTeamNearBall(data, th1, th2)) {
                //自分が一番近い
                ball_is_free = 1;
                //if (checkNearestBall(data)) ball_is_free = 1;
            }
#endif
        }

        // ボールがフリーなら
        if (ball_is_free) {
            // ボールゲット
            ballGet_Defence(data);
        }
        // 通常時
        else {
            double x, y, angle;

            // 仲間の数に応じたディフェンス位置
            switch (num) {
                // Alpha + Beta
                case 1:
                    x = DELTA_DEFENCE_X;
                    y = DELTA_DEFENCE_Y;
                    break;
#if DEFENSE_BEHAVIOR == 2 || DEFENSE_BEHAVIOR == 4 || DEFENSE_BEHAVIOR == 5 // LIN
                // Alpha + Beta + Gamma
                case 2:
                    switch (data.role) {
                        case Role::Beta:
                            x = GAMMA_DEFENCE_X;
                            y = GAMMA_DEFENCE_Y;
                            break;
                        default:
                            x = DELTA_DEFENCE_X;
                            y = DELTA_DEFENCE_Y;
                            break;
                    }
                    break;

                // Alpha + Beta + Gamma + Delta
                default:
                    if(ball_in_corner == 1){
                        switch (data.role) {
                            case Role::Beta:
                                x = BETA_DEFENCE_X;
                                y = BETA_DEFENCE_Y;
                                break;
                            case Role::Gamma:
                                x = DELTA_DEFENCE_X;
                                y = DELTA_DEFENCE_Y;
                                break;
                            default:
                                x = DELTA_DEFENCE_X;
                                y = DELTA_DEFENCE_Y + 1.5; // LIN: small changes
                                break;
                        }
                    }
                    else if(ball_in_corner == 2){
                        switch (data.role) {
                            case Role::Beta:
                                x = BETA_DEFENCE_X;
                                y = BETA_DEFENCE_Y;
                                break;
                            case Role::Gamma:
                                x = DELTA_DEFENCE_X;
                                y = DELTA_DEFENCE_Y;
                                break;
                            default:
                                x = DELTA_DEFENCE_X;
                                y = DELTA_DEFENCE_Y - 1.5;
                                break;
                        }
                    }
                    else{
                        switch (data.role) {
                            case Role::Beta:
                                x = BETA_DEFENCE_X;
                                y = BETA_DEFENCE_Y;
                                break;
                            case Role::Gamma:
                                x = DELTA_DEFENCE_X;
                                y = DELTA_DEFENCE_Y + 0.5;
                                break;
                            default:
                                x = DELTA_DEFENCE_X;
                                y = DELTA_DEFENCE_Y - 0.5;
                                break;
                        }
                    }
                    break;
#else
                // Alpha + Beta + Gamma
                case 2:
                    switch (data.role) {
                        case Role::Beta:
                            x = GAMMA_DEFENCE_X;
                            y = GAMMA_DEFENCE_Y;
                            break;
                        default:
                            x = DELTA_DEFENCE_X;
                            y = DELTA_DEFENCE_Y;
                            break;
                    }
                    break;

                // Alpha + Beta + Gamma + Delta
                default:
                    switch (data.role) {
                        case Role::Beta:
                            x = BETA_DEFENCE_X;
                            y = BETA_DEFENCE_Y;
                            break;
                        case Role::Gamma:
                            x = DELTA_DEFENCE_X;
                            y = DELTA_DEFENCE_Y + 0.5;
                            break;
                        default:
                            x = DELTA_DEFENCE_X;
                            y = DELTA_DEFENCE_Y - 0.5;
                            break;
                    }
                    break;
#endif
            }

            // 予測ゲイン
            const double t = 0.3;

            // ボール予測
            Position ball;
            ball.x = data.ball.position.x + t * data.ball.speed.x;
            ball.y = data.ball.position.y + t * data.ball.speed.y;

#if DEFENSE_BEHAVIOR == 2 || DEFENSE_BEHAVIOR == 4 || DEFENSE_BEHAVIOR == 5// LIN
            // 目標位置を計算
            Position target;
            int flag;

            if(ball_in_corner != 0){
                target.x = x;
                target.y = y;
                target.angle = muAngle(data.position, data.ball.position);

                // 回避フラグ
                int flag = MOVE_AVOID_OBSTACLE|MOVE_AVOID_BALL_1M|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;
            }
            else{

                // ゴール中心座標に変換
                x -= data.myGoal.position.x;
                y -= data.myGoal.position.y;
                angle = muAngle(data.myGoal.position, ball);

                target.x = data.myGoal.position.x + x * cos(angle) - y * sin(angle);
                target.y = data.myGoal.position.y + x * sin(angle) + y * cos(angle);
                target.angle = muAngle(data.position, data.ball.position);

                // 回避フラグ
                int flag = MOVE_AVOID_OBSTACLE|MOVE_AVOID_BALL_1M|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;

            }
#else
            // ゴール中心座標に変換
            x -= data.myGoal.position.x;
            y -= data.myGoal.position.y;
            angle = muAngle(data.myGoal.position, ball);

            // 目標位置を計算
            Position target;
            target.x = data.myGoal.position.x + x * cos(angle) - y * sin(angle);
            target.y = data.myGoal.position.y + x * sin(angle) + y * cos(angle);
            target.angle = muAngle(data.position, data.ball.position);

            // 回避フラグ
            int flag = MOVE_AVOID_OBSTACLE|MOVE_AVOID_BALL_1M|MOVE_AVOID_PENALTY_AREA|MOVE_AVOID_GOAL_AREA|MOVE_AVOID_OUT_OF_FIELD;
#endif
            // 移動
            moveto(data, target, flag);
        }
    }
}
