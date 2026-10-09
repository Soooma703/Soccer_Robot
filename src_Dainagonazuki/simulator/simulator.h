#ifndef __HEADER_SIMULATOR__
#define __HEADER_SIMULATOR__

#include ".\odet\odet.h"
#include "..\data\data.h"
#include "..\hardware\hardware.h"

// パラメータ
#define BASE_PARTS_NUM      8       // ベースのパーツ数
#define BASE_JOINT_NUM      13      // ベースのジョイント数
#define WHEEL_PARTS_NUM     3       // ホイールのパーツ数    
#define WHEEL_JOINT_NUM     3       // ホイールのジョイント数    
#define CORE_PARTS_NUM      1       // コアのパーツ数
#define CORE_JOINT_NUM      3       // コアのパーツ数
#define FRAME_PARTS_NUM     3       // フレームのパーツ数
#define FRAME_JOINT_NUM     15      // フレームのパーツ数
#define HEAD_PARTS_NUM      1       // ヘッドのパーツ数
#define HEAD_JOINT_NUM      3       // ヘッドのパーツ数
const dReal ROBOT_BASE1[3] = {0.050, 0.450, 0.10};        // ベース
const dReal ROBOT_BASE2[3] = {0.050, 0.187, 0.10};        // ベース兼フィンガー
const dReal ROBOT_BASE3[3] = {0.050, 0.087, 0.10};        // ベース(後ろのやつ)
const dReal ROBOT_BASE4[3] = {0.087, 0.050, 0.10};        // 内フィンガー
const dReal ROBOT_CORE[3]  = {0.250, 0.250, 0.30};        // コア
const dReal ROBOT_FRAME[3] = {0.050, 0.087, 0.45};        // フレーム
const dReal ROBOT_GOALIE[3]= {0.010, 0.700, 0.60};        // ゴーリー用

// Robotクラス
class Robot {
public:
    // コンストラクタとデストラクタ
    Robot();
    virtual ~Robot();

    // 外部からアクセスできるメンバ
    int  available;                                                     // 利用可能か
    void make(const char *name, dtWorld &world, const dVector3 pos);    // 生成
    void setSpeed(double  vx,  double vy,  double vr);                  // 速度設定
    void getSpeed(double &vx, double &vy, double &vr);                  // 速度取得
    void kick(dtObject &ball, int power, int option);                   // キック
    void draw(void);                                                    // 描画
    void destroy(void);                                                 // 破壊
    void explode(void);                                                 // 破壊

    // キャスト
    operator HANDLE() const {return (HANDLE)process;}           // HANDLE
    operator dBodyID() const {return (dBodyID)core[0];}         // dBodyID
    operator dGeomID() const {return (dGeomID)core[0];}         // dGeomID

protected:
    // 外部からアクセスできないメンバ
    MuProcess process;                                           // プロセス
    dsSound  se_shoot, se_pass, se_destroy;                     // 効果音
    dtObject base[BASE_PARTS_NUM];                              // 土台
    dtObject wheel[WHEEL_PARTS_NUM];                            // 車輪
    dtObject core[CORE_PARTS_NUM];                              // コア
    dtObject frame[FRAME_PARTS_NUM];                            // フレーム
    dtObject head[HEAD_PARTS_NUM];                              // ヘッド
    dtJoint  base_joint[BASE_JOINT_NUM];                        // 土台ジョイント
    dtJoint  wheel_joint[WHEEL_JOINT_NUM];                      // 車輪ジョイント
    dtJoint  core_joint[CORE_JOINT_NUM];                        // コアジョイント
    dtJoint  frame_joint[FRAME_JOINT_NUM];                      // フレームジョイント
    dtJoint  head_joint[HEAD_JOINT_NUM];                        // ヘッドジョイント
};

// Enemyクラス
class Enemy : public Robot {
public:
    // コンストラクタとデストラクタ
    Enemy();
    ~Enemy();
    void make(const char *name, dtWorld &world, const dVector3 pos);    // 生成
    void draw(void);                                                    // 描画
    void kick(dtObject &ball, int power,  int option);                  // キック
};

// Fieldクラス
class Field {
public:
    // コンストラクタとデストラクタ
    Field();
    ~Field();

    // メンバ関数
    void make(dtWorld &world);                                  // 生成
    void destroy(void);                                         // 破壊
    void draw(Robot robot[], Enemy enemy[], dtObject &ball);    // 描画

private:
    // メンバ変数
    dtObject wall[8];                                           // 壁
    dtObject goal[7];                                           // ゴール
    dtObject goal2[7];                                          // 敵ゴール

    // メンバ関数
    void drawWall(void);
    void drawLine(void);
    void drawGoal(void);
    void drawGoal2(void);
};

// データエミュレーション
void getRobotData(Robot robot[], Enemy enemy[], dtObject &ball);
void getEnemyData(Robot robot[], Enemy enemy[], dtObject &ball);

// 制御
void control(Robot robot[], Enemy enemy[], dtObject &ball);

// プレイヤー選択
dBodyID getPlayerID(Robot robot[], Enemy enemy[], dtObject &ball);

// 視点
void view(Robot robot[], Enemy enemy[], dtObject &ball);

// マップ
void drawMap(Robot robot[], Enemy enemy[], dtObject &ball);

#endif