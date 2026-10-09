#include ".\odet.h"

using namespace odet;

//-----------------------------------------------------------------------------
// World::World()
// コンストラクタです Worldクラスが生成される際に呼ばれます
//-----------------------------------------------------------------------------
World::World()
{
    // 初期化
    world = NULL;
    space = NULL;
    contactgroup = NULL;
    ground = NULL;

    // 生成
    //create();
}

//-----------------------------------------------------------------------------
// World::~World()
// デストラクタです Worldクラスが破棄される際に呼ばれます
//-----------------------------------------------------------------------------
World::~World()
{
    // 破壊
    //destroy();

    // ODE終了
    //dCloseODE();
}

//-----------------------------------------------------------------------------
// World::make(引数なし)
// 生成
// 戻り値 なし
//-----------------------------------------------------------------------------
void World::create(void)
{
    // ワールド
    if (!world) {
        world = dWorldCreate();
        dWorldSetGravity(world, 0, 0, -9.8);
        dWorldSetContactSurfaceLayer(world, 0.001);
        dWorldSetContactMaxCorrectingVel(world, 100.0);
        dWorldSetMaxAngularSpeed(world, 1000.0);
    }

    // 空間
    if (!space) space = dHashSpaceCreate(0);

    // 地面
    if (space) {
        if (!ground) ground = dCreatePlane(space, 0, 0, 1, 0);
    }

    // ジョイントグループ
    if (!contactgroup) contactgroup = dJointGroupCreate(0);
}

//-----------------------------------------------------------------------------
// callback(何かのデータのポインタ, ジオメトリ1, ジオメトリ2) 
// 衝突検出
// 戻り値 なし
//-----------------------------------------------------------------------------
void World::callback(void *data, dGeomID o1, dGeomID o2) 
{
    World *w = (World*)data;
    if (w) w->collide(o1, o2);
}

//-----------------------------------------------------------------------------
// World::collide(ジオメトリ1, ジオメトリ2)
// 衝突検出
// 戻り値 なし
//-----------------------------------------------------------------------------
void World::collide(dGeomID o1, dGeomID o2)
{
    dBodyID b1 = dGeomGetBody(o1);
    dBodyID b2 = dGeomGetBody(o2);

    // ジョイントで繋がれたやつは無視してね
    if (b1 && b2 && dAreConnectedExcluding(b1, b2, dJointTypeContact)) return;

    // 接触点
    const int N = 10;
    dContact contact[N];
 
    // 衝突情報の生成
    int n = dCollide(o1, o2, N, &contact[0].geom, sizeof(dContact));
    if (n > 0) {
        for (int i = 0; i < n; i++) {
            contact[i].surface.mode       = dContactApprox1|dContactSlip1|dContactSlip2|dContactBounce|dContactSoftERP|dContactSoftCFM;
            contact[i].surface.mu         = 1.0;     // 摩擦係数
            contact[i].surface.slip1      = 0.1;     // スリップ1
            contact[i].surface.slip2      = 0.1;     // スリップ2
            contact[i].surface.bounce     = 0.5;     // 反発係数 
            contact[i].surface.bounce_vel = 0.0;     // 反発に必要な最低速度
            contact[i].surface.soft_erp   = 0.2;     // ERP（物体の反発性）
            contact[i].surface.soft_cfm   = 1e-9;    // CFM（物体のやわらかさ）

            // 接触ジョイントの生成 
            dJointID c = dJointCreateContact(world, contactgroup, &contact[i]);

            // 接触している2つの剛体を接触ジョイントにより拘束
            dJointAttach(c, b1, b2);
        }
    }
}

//-----------------------------------------------------------------------------
// World::step(ステップサイズ)
// ステップ
// 戻り値 なし
//-----------------------------------------------------------------------------
void World::step(dReal stepsize)
{
    // ステップを進める
    dSpaceCollide(space, this, &callback);
    if (stepsize > 0.05) stepsize = 0.05;
    if (stepsize < 0.01) stepsize = 0.01;
    dWorldQuickStep(world, stepsize);
    dJointGroupEmpty(contactgroup);
}

//-----------------------------------------------------------------------------
// World::destroy(引数なし)
// 破棄
// 戻り値 なし
//-----------------------------------------------------------------------------
void World::destroy(void)
{
    // ワールド
    if (world) {
        dWorldDestroy(world);
        world = NULL;
    }

    // 空間
    if (space) {
        dSpaceDestroy(space);
        space = NULL;
    }

    // 地面
    if (space) {
        if (ground) {
            dGeomDestroy(ground);
            ground = NULL;
        }
    }

    // ジョイントグループ
    if (contactgroup) {
        dJointGroupDestroy(contactgroup);
        contactgroup = NULL;
    }
}

//-----------------------------------------------------------------------------
// World::operator=(ワールドID)
// 代入演算子に対するオーバーロードです dWorldIDを代入します
//-----------------------------------------------------------------------------
World& World::operator=(const dWorldID world)
{
    if (this->world) dWorldDestroy(this->world);
    this->world = world;
    return *this;
}

//-----------------------------------------------------------------------------
// World::operator=(スペースID)
// 代入演算子に対するオーバーロードです dSpaceIDを代入します
//-----------------------------------------------------------------------------
World& World::operator=(const dSpaceID space)
{
    if (this->space) dSpaceDestroy(this->space);
    this->space = space;
    return *this;
}

//-----------------------------------------------------------------------------
// World::operator=(ジオメトリID)
// 代入演算子に対するオーバーロードです dGeomIDを代入します
//-----------------------------------------------------------------------------
World& World::operator=(const dGeomID ground)
{
    if (this->ground) dGeomDestroy(this->ground);
    this->ground = ground;
    return *this;
}

//-----------------------------------------------------------------------------
// World::operator=(ジョイントグループID)
// 代入演算子に対するオーバーロードです dJointGroupIDを代入します
//-----------------------------------------------------------------------------
World& World::operator=(const dJointGroupID contactGroup)
{
    if (this->contactgroup) dJointGroupDestroy(this->contactgroup);
    this->contactgroup = contactGroup;
    return *this;
}

//-----------------------------------------------------------------------------
// Object::Object()
// コンストラクタです Objectクラスが生成される際に呼ばれます
//-----------------------------------------------------------------------------
Object::Object()
{
    // 初期化
    body = NULL;
    geom = NULL;
}

//-----------------------------------------------------------------------------
// Object::~Object()
// デストラクタです Objectクラスが破棄される際に呼ばれます
//-----------------------------------------------------------------------------
Object::~Object()
{
    destroy();
}

//-----------------------------------------------------------------------------
// Object::sphere(ワールド、質量、半径)
// カプセルの作成
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::sphere(World &w, dReal m, dReal r)
{
    // 破壊
    destroy();

    // ボディ
    body = dBodyCreate(w);

    // 質量
    dMass mass;
    dMassSetSphereTotal(&mass, m, r);
    dBodySetMass(body, &mass);

    // ジオメトリ
    geom = dCreateSphere(w, r);
    dGeomSetBody(geom, body);

    // 配置
    dBodySetPosition(body, 0.0, 0.0, r);
}

//-----------------------------------------------------------------------------
// Object::box(ワールド、質量、長さ、幅、高さ)
// 立方体の作成
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::box(World &w, dReal m, dReal lx, dReal ly, dReal lz)
{
    // 破壊
    destroy();

    // ボディ
    body = dBodyCreate(w);

    // 質量
    dMass mass;
    dMassSetBoxTotal(&mass, m, lx, ly, lz);
    dBodySetMass(body, &mass);

    // ジオメトリ
    geom = dCreateBox(w, lx, ly, lz);
    dGeomSetBody(geom, body);

    // 配置
    dBodySetPosition(body, 0.0, 0.0, 0.5*lz);
}

//-----------------------------------------------------------------------------
// Object::capsule(ワールド、質量、半径、高さ)
// カプセルの作成
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::capsule(World &w, dReal m, dReal r, dReal l)
{
    // 破壊
    destroy();

    // ボディ
    body = dBodyCreate(w);

    // 質量
    dMass mass;
    dMassSetCapsuleTotal(&mass, m, 3, r, l);
    dBodySetMass(body, &mass);

    // ジオメトリ
    geom = dCreateCapsule(w, r, l);
    dGeomSetBody(geom, body);

    // 配置
    dBodySetPosition(body, 0.0, 0.0, 0.5*l+r);
}

//-----------------------------------------------------------------------------
// Object::cylinder(ワールド、質量、半径、高さ)
// カプセルの作成
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::cylinder(World &w, dReal m, dReal r, dReal l)
{
    // 破壊
    destroy();

    // ボディ
    body = dBodyCreate(w);

    // 質量
    dMass mass;
    dMassSetCylinderTotal(&mass, m, 3, r, l);
    dBodySetMass(body, &mass);

    // ジオメトリ
    geom = dCreateCylinder(w, r, l);
    dGeomSetBody(geom, body);

    // 配置
    dBodySetPosition(body, 0.0, 0.0, 0.5*l);
}

//-----------------------------------------------------------------------------
// Object::destroy(引数なし)
// 破棄
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::destroy(void)
{
    if (body) {
        dBodyDestroy(body);
        body = NULL;
    }
    if (geom) {
        dGeomDestroy(geom);
        geom = NULL;
    }
}

//-----------------------------------------------------------------------------
// Object::draw(引数なし)
// 描画
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::draw(void)
{
    if (!geom) return;
    const dReal *pos = dGeomGetPosition(geom);
    const dReal *R = dGeomGetRotation(geom);

    switch (dGeomGetClass(geom)) {
        case dBoxClass: {
            dVector3 sides;
            dGeomBoxGetLengths(geom, sides);
            dsDrawBox(pos, R, sides);
            break;
        }
        case dSphereClass: {
            dsDrawSphere(pos, R, dGeomSphereGetRadius(geom));
            break;
        }
        case dCapsuleClass: {
            dReal radius, length;
            dGeomCapsuleGetParams(geom, &radius, &length);
            dsDrawCapsule(pos, R, length, radius);
            break;
        }
        case dCylinderClass: {
            dReal radius, length;
            dGeomCylinderGetParams(geom, &radius, &length);
            dsDrawCylinder(pos, R, length, radius);
            break;
        }
    }
}

//-----------------------------------------------------------------------------
// Object::setPosition(位置ベクトル)
// 位置設定
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::setPosition(dVector3 pos)
{
    if (!geom) return;
    dGeomSetPosition(geom, pos[0], pos[1], pos[2]);
}

//-----------------------------------------------------------------------------
// Object::setPosition(x座標、y座標、z座標)
// 位置設定
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::setPosition(dReal x, dReal y, dReal z)
{
    if (!geom) return;
    dGeomSetPosition(geom, x, y, z);
}

//-----------------------------------------------------------------------------
// Object::setRotation(回転行列)
// 姿勢設定
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::setRatation(dMatrix3 R)
{
    if (!geom) return;
    dGeomSetRotation(geom, R);
}

//-----------------------------------------------------------------------------
// Object::setRotation(x軸周りの回転角度[rad]、y軸周りの回転角度[rad]、z軸周りの回転角度[rad])
// 姿勢設定
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::setRatation(dReal roll, dReal pitch, dReal yaw)
{
    if (!geom) return;

    dMatrix3 R1, R2, R3, R4, R5;
    dRFromAxisAndAngle(R1, 1, 0, 0, roll);        // x軸
    dRFromAxisAndAngle(R2, 0, 1, 0, pitch);        // y軸
    dRFromAxisAndAngle(R3, 0, 0, 1, yaw);        // z軸

    dMultiply0(R4, R2, R1, 3, 3, 3);
    dMultiply0(R5, R3, R4, 3, 3, 3);
    dGeomSetRotation(geom, R5);
}

//-----------------------------------------------------------------------------
// Object::getPosition(引数なし)
// 位置取得
// 戻り値 位置
//-----------------------------------------------------------------------------
const dReal *Object::getPosition()
{
    if (!geom) return 0;
    return dGeomGetPosition(geom);
}

//-----------------------------------------------------------------------------
// Object::getRotation(引数なし)
// 姿勢取得
// 戻り値 姿勢
//-----------------------------------------------------------------------------
const dReal *Object::getRotation()
{
    if (!geom) return 0;
    return dGeomGetRotation(geom);
}


//-----------------------------------------------------------------------------
// Object::getPosition(X座標, Y座標, Z座標)
// 位置取得
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::getPosition(dReal &x, dReal &y, dReal &z)
{
    if (geom) {
        const dReal *pos = dGeomGetPosition(geom);
        x = pos[0];
        y = pos[1];
        z = pos[2];
    }
}

//-----------------------------------------------------------------------------
// Object::getRatation(ロール角, ピッチ角, ヨー角)
// 姿勢取得
// 戻り値 なし
//-----------------------------------------------------------------------------
void Object::getRotation(dReal &roll, dReal &pitch, dReal &yaw)
{
    if (geom) {
        const dReal *rot = dGeomGetRotation(geom);
        roll  = atan2(rot[9], rot[10]);
        pitch = atan2(-rot[8], sqrt(rot[9]*rot[9] + rot[10]*rot[10]));
        yaw   = atan2(rot[4], rot[0]);
    }
}

//-----------------------------------------------------------------------------
// Object::operator=(ボディID)
// 代入演算子に対するオーバーロードです dBodyIDを代入します
//-----------------------------------------------------------------------------
Object& Object::operator=(const dBodyID body)
{
    if (this->body) dBodyDestroy(this->body);
    this->body = body;
    return *this;
}

//-----------------------------------------------------------------------------
// Object::operator=(ジオメトリID)
// 代入演算子に対するオーバーロードです dGeomIDを代入します
//-----------------------------------------------------------------------------
Object& Object::operator=(const dGeomID geom)
{
    if (this->geom) dGeomDestroy(this->geom);
    this->geom = geom;
    return *this;
}

//-----------------------------------------------------------------------------
// Joint::Joint()
// コンストラクタです Jointクラスが生成される際に呼ばれます
//-----------------------------------------------------------------------------
Joint::Joint()
{
    // 初期化
    joint = NULL;
}

//-----------------------------------------------------------------------------
// Joint::~Joint()
// デストラクタです Jointクラスが破棄される際に呼ばれます
//-----------------------------------------------------------------------------
Joint::~Joint()
{
    destroy();
}

//-----------------------------------------------------------------------------
// Joint::ball(ワールド, 物体1, 物体2)
// ボールジョイント
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::ball(World &w, Object &o1, Object &o2)
{
    // 破壊
    destroy();

    // 生成
    joint = dJointCreateBall(w, 0);
    dJointAttach(joint, o1, o2);
}

//-----------------------------------------------------------------------------
// Joint::hinge(ワールド, 物体1, 物体2)
// ヒンジジョイント
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::hinge(World &w, Object &o1, Object &o2)
{
    // 破壊
    destroy();

    // 生成
    joint = dJointCreateHinge(w, 0);
    dJointAttach(joint, o1, o2);
}

//-----------------------------------------------------------------------------
// Joint::slider(ワールド, 物体1, 物体2)
// スライダジョイント
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::slider(World &w, Object &o1, Object &o2)
{
    // 破壊
    destroy();

    // 生成
    joint = dJointCreateSlider(w, 0);
    dJointAttach(joint, o1, o2);
}

//-----------------------------------------------------------------------------
// Joint::universal(ワールド, 物体1, 物体2)
// ユニバーサルジョイント
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::universal(World &w, Object &o1, Object &o2)
{
    // 破壊
    destroy();

    // 生成
    joint = dJointCreateUniversal(w, 0);
    dJointAttach(joint, o1, o2);
}

//-----------------------------------------------------------------------------
// Joint::hinge2(ワールド, 物体1, 物体2)
// ヒンジジョイント
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::hinge2(World &w, Object &o1, Object &o2)
{
    // 破壊
    destroy();

    // 生成
    joint = dJointCreateHinge2(w, 0);
    dJointAttach(joint, o1, o2);
}

//-----------------------------------------------------------------------------
// Joint::fixed(ワールド, 物体1, 物体2)
// 固定ジョイント
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::fixed(World &w, Object &o1, Object &o2)
{
    // 破壊
    destroy();

    // 生成
    joint = dJointCreateFixed(w, 0);
    dJointAttach(joint, o1, o2);

    // 固定ジョイントを設定
    dJointSetFixed(joint);
}

//-----------------------------------------------------------------------------
// Joint::amotor(ワールド, 物体1, 物体2)
// Aモータ
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::amotor(World &w, Object &o1, Object &o2, int anum)
{
    // 破壊
    destroy();

    // 生成
    joint = dJointCreateAMotor(w, 0);
    dJointSetAMotorNumAxes(joint, anum);
    dJointAttach(joint, o1, o2);
}

//-----------------------------------------------------------------------------
// Joint::setAnchor(X座標, Y座標, Z座標)
// アンカーを設定
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::setAnchor(dReal x, dReal y, dReal z)
{
    switch (dJointGetType(joint)) {
        case dJointTypeBall:
            dJointSetBallAnchor(joint, x, y, z);
            break;
        case dJointTypeHinge:
            dJointSetHingeAnchor(joint, x, y, z);
            break;
        case dJointTypeUniversal:
            dJointSetUniversalAnchor(joint, x, y, z);
            break;
        case dJointTypeHinge2:
            dJointSetHinge2Anchor(joint, x, y, z);
            break;
        default:
            break;
    }
}

//-----------------------------------------------------------------------------
// Joint::setAxis(X軸, Y軸, Z軸)
// 軸を設定
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::setAxis(dReal x, dReal y, dReal z)
{
    switch (dJointGetType(joint)) {
        case dJointTypeHinge:
            dJointSetHingeAxis(joint, x, y, z);
            break;
        case dJointTypeSlider:
            dJointSetSliderAxis(joint, x, y, z);
            break;
        default:
            break;
    }
}

//-----------------------------------------------------------------------------
// Joint::setAxis(軸番号, 相対回転モード, X軸, Y軸, Z軸)
// 軸を設定
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::setAxis(int anum, int rel, dReal x, dReal y, dReal z)
{
    switch (dJointGetType(joint)) {
        case dJointTypeAMotor:
            dJointSetAMotorAxis(joint, anum, rel, x, y, z);
            break;
        default:
            break;
    }
}

//-----------------------------------------------------------------------------
// Joint::setAxis(X軸, Y軸, Z軸, X軸, Y軸, Z軸)
// 軸を設定
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::setAxis(dReal x1, dReal y1, dReal z1, dReal x2, dReal y2, dReal z2)
{
    switch (dJointGetType(joint)) {
        case dJointTypeUniversal:
            dJointSetUniversalAxis1(joint, x1, y1, z1);
            dJointSetUniversalAxis2(joint, x2, y2, z2);
            break;
        case dJointTypeHinge2:
            dJointSetHinge2Axis1(joint, x1, y1, z1);
            dJointSetHinge2Axis2(joint, x2, y2, z2);
            break;
        default:
            break;
    }
}

//-----------------------------------------------------------------------------
// Joint::setParam(パラメータ, 値)
// パラメータを設定
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::setParam(int parameter, dReal value)
{
    switch (dJointGetType(joint)) {
        case dJointTypeBall:
            dJointSetBallParam(joint, parameter, value);
            break;
        case dJointTypeHinge:
            dJointSetHingeParam(joint, parameter, value);
            break;
        case dJointTypeSlider:
            dJointSetSliderParam(joint, parameter, value);
            break;
        case dJointTypeUniversal:
            dJointSetUniversalParam(joint, parameter, value);
            break;
        case dJointTypeHinge2:
            dJointSetHinge2Param(joint, parameter, value);
            break;
        case dJointTypeAMotor:
            dJointSetAMotorParam(joint, parameter, value);
            break;
        case dJointTypeFixed:
            dJointSetFixedParam(joint, parameter, value);
            break;
        default:
            break;
    }
}

//-----------------------------------------------------------------------------
// Joint::destroy(引数なし)
// 破棄
// 戻り値 なし
//-----------------------------------------------------------------------------
void Joint::destroy(void)
{
    if (joint) {
        dJointDestroy(joint);
        joint = NULL;
    }
}

//-----------------------------------------------------------------------------
// Joint::operator=(ジオメトリID)
// 代入演算子に対するオーバーロードです dJointIDを代入します
//-----------------------------------------------------------------------------
Joint& Joint::operator=(const dJointID joint)
{
    if (this->joint) dJointDestroy(this->joint);
    this->joint = joint;
    return *this;
}