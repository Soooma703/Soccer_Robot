#ifndef __HEADER_ODET__
#define __HEADER_ODET__

#include <musashi.h>

// Open Dynamics Engine
#include <ode/ode.h>
#include <drawstuff/drawstuff.h>

// OpenGL
#include <GL/gl.h>
#include <GL/glu.h>

// ODE TOOL
namespace odet {
    // ワールド
    class World {
    public:
        World();                                                    // コンストラクタ
        ~World();                                                   // デストラクタ
        void create(void);                                          // 生成
        void destroy(void);                                         // 破壊
        void step(dReal stepsize);                                  // ステップ
        void reset(void);                                           // リセット
        operator dWorldID() const {return world;}                   // キャストdWorldID
        operator dSpaceID() const {return space;}                   // キャストdSpaceID
        operator dGeomID()  const {return ground;}                  // キャストdGeomID
        operator dJointGroupID() const {return contactgroup;}       // キャストdJointGroupID
        World& operator=(const dWorldID world);                     // 代入dWorldID
        World& operator=(const dSpaceID space);                     // 代入dSpaceID
        World& operator=(const dGeomID ground);                     // 代入dGeomID
        World& operator=(const dJointGroupID contactgroup);         // 代入dJointGroupID
    private:
        dWorldID world;                                             // ワールド
        dSpaceID space;                                             // スペース
        dGeomID  ground;                                            // 地面
        dJointGroupID contactgroup;                                 // ジョイントグループ
        static void callback(void *data, dGeomID o1, dGeomID o2);   // コールバック
        virtual void collide(dGeomID o1, dGeomID o2);               // 衝突検出
    };

    // オブジェクト
    class Object {
    public:
        Object();                                                   // コンストラクタ
        ~Object();                                                  // デストラクタ
        void sphere(World &w, dReal m, dReal r);                    // 質量m[kg] 半径r[m] の球を生成
        void capsule(World &w, dReal m, dReal r, dReal l);          // 質量m[kg] 半径r[m] 長さl[m] のカプセルを生成
        void cylinder(World &w, dReal m, dReal r, dReal l);         // 質量m[kg] 半径r[m] 長さl[m] の円柱を生成
        void box(World &w, dReal m, dReal lx, dReal ly, dReal lz);  // 質量m[kg] 長さlx[m] 幅ly[m] 高さlz[m] の立方体を生成
        void draw(void);                                            // 描画
        void destroy(void);                                         // 破壊
        void setPosition(dVector3 pos);                             // 位置設定(位置ベクトル)
        void setPosition(dReal x, dReal y, dReal z);                // 位置設定(x座標[m]、y座標[m]、z座標[m])
        void setRatation(dMatrix3 R);                               // 姿勢設定(姿勢行列)
        void setRatation(dReal roll, dReal pitch, dReal yaw);       // 姿勢設定(x軸回転[rad]、y軸回転[rad]、z軸回転[rad])
        const dReal *getPosition(void);                             // 位置取得
        const dReal *getRotation(void);                             // 姿勢取得
        void getPosition(dReal &x, dReal &y, dReal &z);             // 位置取得
        void getRotation(dReal &roll, dReal &pitch, dReal &yaw);    // 姿勢取得
        operator dBodyID() const {return body;}                     // キャストdBodyID
        operator dGeomID() const {return geom;}                     // キャストdGeomID
        Object& operator=(const dBodyID body);                      // 代入dBodyID
        Object& operator=(const dGeomID geom);                      // 代入dGeomID
    private:
        dBodyID body;                                               // ボディ
        dGeomID geom;                                               // ジオメトリ
    };

    // ジョイント
    class Joint {
    public:
        Joint();                                                    // コンストラクタ
        ~Joint();                                                   // デストラクタ
        void ball(World &w, Object &o1, Object &o2);                // ボール
        void hinge(World &w, Object &o1, Object &o2);               // ヒンジ
        void slider(World &w, Object &o1, Object &o2);              // スライダ
        void universal(World &w, Object &o1, Object &o2);           // ユニバーサル
        void hinge2(World &w, Object &o1, Object &o2);              // ヒンジ2
        void fixed(World &w, Object &o1, Object &o2);               // 
        void amotor(World &w, Object &o1, Object &o2, int anum);    // Aモータ
        void setAxis(dReal x, dReal y, dReal z);                    // 軸設定
        void setAxis(int anum, int rel, dReal x, dReal y, dReal z);
        void setAxis(dReal x1, dReal y1, dReal z1, dReal x2, dReal y2, dReal z2);
        void setAnchor(dReal x, dReal y, dReal z);                  // アンカー設定
        void setParam(int parameter, dReal value);                  // パラメータ設定
        void destroy(void);                                         // 破壊
        operator dJointID() const {return joint;}                   // キャストdJointID
        Joint& operator=(const dJointID joint);                     // 代入dJointID
    private:
        dJointID joint;
    };
}

// 別形式の呼び出し
typedef odet::World  dtWorld;
typedef odet::Object dtObject;
typedef odet::Joint  dtJoint;

#endif