#include ".\simulator.h"

//-----------------------------------------------------------------------------
// getRobotData(ロボット, 敵ロボット, ボール)
// データエミュレーション
// 戻り値 なし
//-----------------------------------------------------------------------------
void getRobotData(Robot robot[], Enemy enemy[], dtObject &ball)
{
    // プレーヤと味方ロボット
    for (int i = 0; i < MAX_ROBOT_NUM; i++) {
        // 共有メモリを開く
        Data *data = (Data*)MapViewOfFile(robot[i], FILE_MAP_ALL_ACCESS, 0, 0, 0);

        if (data) {
            // ステータス
            data->id = i + 1;
            data->color = CYAN;
            if (data->id == ID_GOALIE) data->role = Role::Goalie;

            // ループタイム
            //data->loopTime = dsElapsedTime() * 1000;
			data->SRloopTime = dsElapsedTime() * 1000;

            // 自己位置
            const dReal *robot_xyz   = dBodyGetPosition(robot[i]);
            const dReal *robot_hpr   = dBodyGetRotation(robot[i]);
            const dReal *robot_speed = dBodyGetLinearVel(robot[i]);
            data->position.x = robot_xyz[0];
            data->position.y = robot_xyz[1];
            data->position.angle = atan2(robot_hpr[4], robot_hpr[0]);
            data->speed.x = robot_speed[0];
            data->speed.y = robot_speed[1];
            data->speed.norm = muNorm(data->speed);
            data->speed.theta = muTheta(data->speed);

            // ボール
            Object tmpBall;
            const dReal *ball_xyz = dBodyGetPosition(ball);
            const dReal *ball_speed = dBodyGetLinearVel(ball);
            tmpBall.position.x = ball_xyz[0];
            tmpBall.position.y = ball_xyz[1];
            tmpBall.position.z = ball_xyz[2];
            tmpBall.distance = muDistance(data->position, tmpBall.position);
            tmpBall.angle = muAngle(data->position, tmpBall.position, data->position.angle);

            // ボールが遠い
            if (tmpBall.distance > 7.0) tmpBall.distance = -1.0;

            //// ボールが障害物に遮られている
            //for (int j = 0; j < MAX_OBSTACLE_NUM; j++) {
            //    if (data->obstacles[j].raw.distance > 0.0) {
            //        if (data->obstacles[j].raw.distance < tmpBall.distance) {
            //            if (muAngleDifference(data->obstacles[j].raw.angle, tmpBall.angle) < 0.1) tmpBall.distance = -1.0;
            //       }
            //    }
            //}

            // 仲間のボール情報
            Position team;
            for (int j = 0; j < MAX_ROBOT_NUM; j++) {
                if (data->teammates[j].available) {
                    if (data->teammates[j].ball.raw.distance > 0.0) {
                        double weight = 1.0/pow2(-data->teammates[j].ball.raw.distance);
                        team.x += weight * (data->teammates[j].position.x + data->teammates[j].ball.distance * cos(data->teammates[j].ball.angle + data->teammates[j].position.angle));
                        team.y += weight * (data->teammates[j].position.y + data->teammates[j].ball.distance * sin(data->teammates[j].ball.angle + data->teammates[j].position.angle));
                        team.confidence += weight;
                    }
                }
            }

            // ボールが見える
            if (tmpBall.distance > 0.0) {
                data->ball.raw.distance = tmpBall.distance;
                data->ball.raw.angle = tmpBall.angle;
                data->ball.distance = data->ball.raw.distance;
                data->ball.angle = data->ball.raw.angle;
                data->ball.position = tmpBall.position;
                data->ball.speed.x = ball_speed[0];
                data->ball.speed.y = ball_speed[1];
                data->ball.speed.norm = muNorm(data->ball.speed);
                data->ball.speed.theta = muTheta(data->ball.speed);
                data->ball.time = muGetTickCount();
            }
            // ボールが見えない
            else {
                // 生データ
                data->ball.raw.distance = -1.0;
                data->ball.raw.angle = 0.0;

                // 少しの間だけ予測
                if (muGetTickCount() - data->ball.time < 3000) {
                    data->ball.position.x += data->ball.speed.x * data->loopTime * 0.001;
                    data->ball.position.y += data->ball.speed.y * data->loopTime * 0.001;
                    data->ball.position.z += data->ball.speed.z * data->loopTime * 0.001;
                    data->ball.distance = muDistance(data->position, data->ball.position);
                    data->ball.angle = muAngle(data->position, data->ball.position, data->position.angle);
                }
                // 予測できない
                else {
                    // 仲間がいる
                    if (team.confidence > 0.0) {
                        // ボール位置を共有
                        data->ball.position.x  = team.x / team.confidence;
                        data->ball.position.y  = team.y / team.confidence;
                        data->ball.position.z  = 0.0;
                        data->ball.speed.x     = 0.0;
                        data->ball.speed.y     = 0.0;
                        data->ball.speed.z     = 0.0;
                        data->ball.speed.norm  = muNorm(data->ball.speed);
                        data->ball.speed.theta = muTheta(data->ball.speed);
                        data->ball.distance    = muDistance(data->position, data->ball.position);
                        data->ball.angle       = muAngle(data->position, data->ball.position, data->position.angle);
                    }
                    // 仲間がいない
                    else data->ball = Object();
                }
            }

            // フィールド
            data->center.position.x = 0.0;
            data->center.position.y = 0.0;
            data->center.position.angle = muAngle(data->position, data->center.position);
            data->center.distance = muDistance(data->position, data->center.position);
            data->center.angle = muAngle(data->position, data->center.position, data->position.angle);
            data->greenMoment.distance = data->center.distance * 0.03;
            data->greenMoment.angle = data->center.angle;

            // ゴール
            data->goal.position.x = FIELD_HEIGHT/2.0;
            data->goal.position.y = 0.0;
            data->goal.distance = muDistance(data->position, data->goal.position);
            data->goal.angle = muAngle(data->position, data->goal.position, data->position.angle);
            data->myGoal.position.x = -FIELD_HEIGHT/2.0;
            data->myGoal.position.y = 0.0;
            data->myGoal.distance = muDistance(data->position, data->myGoal.position);
            data->myGoal.angle = muAngle(data->position, data->myGoal.position, data->position.angle);

            // コンパス
            data->hardware.compass = data->position.angle;

			//ハブボールセンサーを無効化
			data->hardware.sensored_ball_distance = 1000;

            // オドメトリ
            robot[i].getSpeed(data->hardware.motors.real.vx, data->hardware.motors.real.vy, data->hardware.motors.real.vr);
            data->odometry.velocity = hypot(data->hardware.motors.real.vx, data->hardware.motors.real.vy);
            data->odometry.angle = atan2(data->hardware.motors.real.vy, data->hardware.motors.real.vx);
            data->odometry.omega = data->hardware.motors.real.vr;

            // 障害物情報
            vector<Obstacle> obstacles;
            for (int j = 0; j < MAX_OBSTACLE_NUM; j++) data->obstacles[j] = Obstacle();

            // 仲間との通信エミュレーション
            for (int j = 0; j < MAX_ROBOT_NUM; j++) {
                // 仲間ですよ
                if (i != j) {
                    // 共有メモリを開く
                    Data *team = (Data*)MapViewOfFile(robot[j], FILE_MAP_ALL_ACCESS, 0, 0, 0);

                    // 仲間が見つかった
                    if (team) {
                        // 情報をコピー
                        data->teammates[j].available = 1;
                        data->teammates[j].time = muGetTickCount();
                        data->teammates[j].id = team->id;
                        data->teammates[j].action = team->action;
                        data->teammates[j].state = team->state;
                        data->teammates[j].role = team->role;
                        data->teammates[j].formation = team->formation;
                        data->teammates[j].haveBall = team->haveBall;
                        data->teammates[j].position = team->position;
                        data->teammates[j].speed = team->speed;
                        data->teammates[j].distance = muDistance(data->position,  data->teammates[j].position);
                        data->teammates[j].angle = muAngle(data->position, data->teammates[j].position, data->position.angle);
                        data->teammates[j].ball = team->ball;
                        data->teammates[j].center = team->center;
                        data->teammates[j].goal = team->goal;
                        data->teammates[j].myGoal = team->myGoal;
                        for (int k = 0; k < MAX_ROBOT_NUM; k++) data->teammates[j].orders[k] = team->orders[k];
                        for (int k = 0; k < MAX_OBSTACLE_NUM; k++) data->teammates[j].obstacles[k] = team->obstacles[k];

                        // 障害物に登録
                        Obstacle tmp;
                        tmp.teammate = 1;
                        tmp.position.x = team->position.x;
                        tmp.position.y = team->position.y;
                        tmp.speed.x = team->speed.x;
                        tmp.speed.y = team->speed.y;
                        tmp.raw.distance = muDistance(data->position, tmp.position);
                        tmp.raw.angle = muAngle(data->position, tmp.position, data->position.angle);
                        obstacles.push_back(tmp);

                        // 共有メモリを閉じる
                        UnmapViewOfFile(team);
                    }
                    else data->teammates[j] = Teammate();
                }
                else data->teammates[j] = Teammate();
            }

            // 敵情報
            for (int j = 0; j < MAX_ROBOT_NUM; j++) {
                // 敵の位置と速度を取得
                if ((dBodyID)enemy[j]) {
                    const dReal *obs_pos = dBodyGetPosition(enemy[j]);
                    const dReal *obs_speed = dBodyGetLinearVel(enemy[j]);
                    Obstacle tmp;
                    tmp.teammate = 0;
                    tmp.position.x = obs_pos[0];
                    tmp.position.y = obs_pos[1];
                    tmp.speed.x = obs_speed[0];
                    tmp.speed.y = obs_speed[1];
                    tmp.raw.distance = muDistance(data->position, tmp.position);
                    tmp.raw.angle = muAngle(data->position, tmp.position, data->position.angle);

                    // 障害物を登録
                    if (tmp.raw.distance < 7.0) obstacles.push_back(tmp);
                }
            }

            // 障害物がありますよ
            if (!obstacles.empty()) {
                // 障害物の数
                const int size = (int)obstacles.size();

                // 近い順にソート
                for (int j = 0; j < size - 1; j++) {
                    for (int k = size - 1; k > j; k--) {
                        if (obstacles[k-1].raw.distance > obstacles[k].raw.distance) swap(obstacles[k], obstacles[k-1]);
                    }
                }

                // 障害物情報を出力
                for (int j = 0; j < size; j++) {
                    if (j < MAX_OBSTACLE_NUM) {
                        data->obstacles[j].teammate    = obstacles[j].teammate;
                        data->obstacles[j].raw         = obstacles[j].raw;
                        data->obstacles[j].position.x  = obstacles[j].position.x;
                        data->obstacles[j].position.y  = obstacles[j].position.y;
                        data->obstacles[j].speed.x     = obstacles[j].speed.x;
                        data->obstacles[j].speed.y     = obstacles[j].speed.y;
                        data->obstacles[j].speed.norm  = muNorm(data->obstacles[j].speed);
                        data->obstacles[j].speed.theta = muTheta(data->obstacles[j].speed);
                        data->obstacles[j].distance    = muDistance(data->position, data->obstacles[j].position);
                        data->obstacles[j].angle       = muAngle(data->position, data->obstacles[j].position, data->position.angle);
                    }
                }
            }

            // 共有メモリを閉じる
            UnmapViewOfFile(data);
        }
    }
}