/*
 * FingerVelocityFnc.c
 *
 * Code generation for function 'FingerVelocityFnc'
 *
 * C source code generated on: Tue Apr 28 00:45:53 2015
 *
 */

/* Include files */
#include "rt_nonfinite.h"
#include "FingerVelocityFnc.h"
#include "norm.h"

/* Function Declarations */
static real_T rt_atan2d_snf(real_T u0, real_T u1);

/* Function Definitions */
static real_T rt_atan2d_snf(real_T u0, real_T u1)
{
  real_T y;
  int32_T b_u0;
  int32_T b_u1;
  if (rtIsNaN(u0) || rtIsNaN(u1)) {
    y = rtNaN;
  } else if (rtIsInf(u0) && rtIsInf(u1)) {
    if (u0 > 0.0) {
      b_u0 = 1;
    } else {
      b_u0 = -1;
    }

    if (u1 > 0.0) {
      b_u1 = 1;
    } else {
      b_u1 = -1;
    }

    y = atan2(b_u0, b_u1);
  } else if (u1 == 0.0) {
    if (u0 > 0.0) {
      y = RT_PI / 2.0;
    } else if (u0 < 0.0) {
      y = -(RT_PI / 2.0);
    } else {
      y = 0.0;
    }
  } else {
    y = atan2(u0, u1);
  }

  return y;
}

void FingerVelocityFnc(real_T robot_vx, real_T robot_vy, real_T robot_vr, real_T
  *fin_r, real_T *fin_l)
{
  real_T b_robot_vx[2];
  int32_T k;
  real_T Vr[2];
  int32_T i0;
  static const real_T a[4] = { 6.123233995736766E-17, 1.0, -1.0,
    6.123233995736766E-17 };

  real_T robot_vel;
  real_T robot_vdeg;
  real_T WRO[3];
  real_T VB[3];
  real_T wB;
  real_T dv0[9];
  static const int8_T iv0[3] = { 0, 0, 1 };

  real_T x;
  static const int8_T b[3] = { 1, 0, 0 };

  static const int8_T b_a[3] = { -1, 0, 0 };

  static const int8_T c_a[3] = { 0, 1, -1 };

  real_T b_VB[3];
  static const real_T dv1[3] = { 0.8137976813493738, -0.49999999999999994,
    -0.29619813272602386 };

  real_T c_VB[3];
  static const real_T dv2[3] = { 0.8137976813493738, 0.49999999999999994,
    0.29619813272602386 };

  /*     %% 最初に設定するパラメータ */
  /* ボール半径 */
  /* ホイール半径 */
  /* ボール中心線（ｙ軸）からホイール接点までの距離 */
  /* ボール中心線（ｘ軸）からホイール接点までの距離 */
  /* h = 0.0635                      %ボール中心平面からホイール接点までの高さ */
  /* lBW = 0.055                     %ボール中心線からホイール接点までの距離 */
  /* z軸周りのホイールの傾き（deg） */
  /* y軸周りのホイールの傾き（deg） */
  /* ロボット中心～ボール中心間距離（ベクトル） */
  /* ロボット中心～ボール中心間距離（スカラー） */
  /* Mu = 0.61;                      %伝達効率 */
  /*     %% 調整するパラメータ */
  /* 回転行列 */
  /* 座標変換(Musashiはロボット座標が90deg左に回転しているため(正面x)) */
  b_robot_vx[0] = robot_vx;
  b_robot_vx[1] = robot_vy;
  for (k = 0; k < 2; k++) {
    Vr[k] = 0.0;
    for (i0 = 0; i0 < 2; i0++) {
      Vr[k] += a[k + (i0 << 1)] * b_robot_vx[i0];
    }
  }

  robot_vel = sqrt(Vr[0] * Vr[0] + Vr[1] * Vr[1]);

  /* ロボット速度（スカラー） */
  robot_vdeg = 57.295779513082323 * rt_atan2d_snf(Vr[1], Vr[0]);

  /* ロボット速度ベクトルの角度（ボール座標系） */
  WRO[0] = 0.0;
  WRO[1] = 0.0;
  WRO[2] = robot_vr;

  /* ロボット角速度（ベクトル） */
  /* ロボット速度（スカラー） */
  /*     %% ロボット速度ベクトルがボールに与えるボール速度ベクトル */
  /*     %% ロボット回転時のボール速度ベクトル */
  /*     %% ボール速度ベクトル */
  VB[0] = robot_vel * cos(3.1415926535897931 * robot_vdeg / 180.0) + (0.0 -
    robot_vr * 0.3);
  VB[1] = robot_vel * sin(3.1415926535897931 * robot_vdeg / 180.0) + robot_vr *
    0.0;

  /*  ボール速度（スカラー） */
  /*  ボール速度ベクトルのなす角 */
  robot_vel = rt_atan2d_snf(VB[1], VB[0]) * 180.0 / 3.1415926535897931;

  /*     %% ボール速度ベクトルの角速度 */
  /*  ボール角速度 */
  wB = sqrt(VB[0] * VB[0] + VB[1] * VB[1]) / 0.11;

  /*  ボール速度ベクトルの単位ベクトル */
  dv0[0] = cos(3.1415926535897931 * (robot_vel + 90.0) / 180.0);
  dv0[3] = -sin(3.1415926535897931 * (robot_vel + 90.0) / 180.0);
  dv0[6] = 0.0;
  dv0[1] = sin(3.1415926535897931 * (robot_vel + 90.0) / 180.0);
  dv0[4] = cos(3.1415926535897931 * (robot_vel + 90.0) / 180.0);
  dv0[7] = 0.0;
  for (k = 0; k < 3; k++) {
    dv0[2 + 3 * k] = iv0[k];
  }

  /*  ボール速度ベクトルの角速度ベクトル */
  /*     %% 左ホイール */
  /*  ボール中心から左ホイールとボール接点までの位置ベクトルrLの導出 */
  /* 角速度の傾き */
  /*     %% 右ホイール */
  /*  ボール中心から右ホイールとボール接点までの位置ベクトルrLの導出 */
  /*     %% 新しい角速度 */
  robot_vel = 0.76331161926121216 * (wB * sin(3.1415926535897931 * (robot_vel +
    90.0) / 180.0) / 0.6460304728887224);
  wB = sqrt(wB * wB + robot_vel * robot_vel);

  /* TwBnx = acosd(((wBx^2)+(wBn^2)-(wByz^2))/(2*wBx*wBn)); */
  /* Ry = [cos((pi*(TwBz))/180) 0 sin((pi*(TwBz))/180); 0 1 0; -sin((pi*(TwBz))/180) 0 cos((pi*(TwBz))/180)]; */
  x = cos(3.1415926535897931 * robot_vdeg / 180.0);
  robot_vel = sin(3.1415926535897931 * robot_vdeg / 180.0);
  for (k = 0; k < 3; k++) {
    WRO[k] = 0.0;
    for (i0 = 0; i0 < 3; i0++) {
      WRO[k] += dv0[k + 3 * i0] * (real_T)b[i0];
    }

    /* Wne1 = [0;1;-1]*cos((pi*(TWB))/180)+[1;0;0]*sin((pi*(TWB))/180) */
    /* Wne1 = [0;1;-1]*cos((pi*(TrL2))/180)+[1;0;0]*sin((pi*(Twb))/180) */
    VB[k] = wB * ((real_T)c_a[k] * x + (real_T)b_a[k] * robot_vel);
  }

  /*     %% */
  /*  左ホイールとボール接点での速度ベクトルVLWの導出 */
  b_VB[0] = VB[1] * 0.083964278118733332 - VB[2] * -0.055;
  b_VB[1] = VB[2] * -0.045 - VB[0] * 0.083964278118733332;
  b_VB[2] = VB[0] * -0.055 - VB[1] * -0.045;

  /*  左ホイールの角速度ベクトルの単位ベクトルの導出 */
  /*  左ホイール角速度ベクトルの単位ベクトルとボール角速度ベクトルの単位ベクトルのなす角 */
  robot_vel = 0.0;
  for (k = 0; k < 3; k++) {
    robot_vel += dv1[k] * WRO[k];
  }

  /*  速度ベクトルの単位ベクトル */
  /* motorLrpm = wheelLrpm*9;  %ギア比を考慮 */
  /* フィンガーモータの向きが座標と逆なのでマイナスを付ける */
  /* fin_l = -motorLrpm; */
  *fin_l = norm(b_VB) * cos(3.1415926535897931 * (57.295779513082323 * acos
    (robot_vel)) / 180.0) / 0.028 * 180.0 / 3.14 / 360.0 * 60.0;

  /*     %% Right */
  /*  左ホイールとボール接点での速度ベクトルVLWの導出 */
  c_VB[0] = VB[1] * 0.083964278118733332 - VB[2] * -0.055;
  c_VB[1] = VB[2] * 0.045 - VB[0] * 0.083964278118733332;
  c_VB[2] = VB[0] * -0.055 - VB[1] * 0.045;

  /*  左ホイールの角速度ベクトルの単位ベクトルの導出 */
  /*  左ホイール角速度ベクトルの単位ベクトルとボール角速度ベクトルの単位ベクトルのなす角 */
  robot_vel = 0.0;
  for (k = 0; k < 3; k++) {
    robot_vel += dv2[k] * WRO[k];
  }

  /*  速度ベクトルの単位ベクトル */
  /* motorRrpm = wheelRrpm*9;   %ギア比を考慮 */
  /* fin_r = motorRrpm; */
  *fin_r = norm(c_VB) * cos(3.1415926535897931 * (57.295779513082323 * acos
    (robot_vel)) / 180.0) / 0.028 * 180.0 / 3.14 / 360.0 * 60.0;

  /*    %% グラフの作成 */
  /* 半径 */
  /* 中心 */
  /* axis([-0.2,0.2,-0.2,0.2,-0.2,0.2]) */
  /* 同じグラフに複数の図をプロット */
  /* ボールの速度ベクトル（赤） */
  /* ロボット回転時のボール速度ベクトル（オレンジ） */
  /* ロボットがボールに与える速度ベクトル（マゼンタ） */
  /* ボール角速度ベクトル（緑） */
  /* 正しいボール角速度ベクトル（水色） */
  /*  Left Wheel */
  /* 左Wとボール接点での速度ベクトル（黒） */
  /* 左Wの速度ベクトル（赤） */
  /* plot3([JL(1,:),WL(1,:)],[JL(2,:),WL(2,:)],[JL(3,:),WL(3,:)],'linewidth',2,'color',[0 0 1]);       %左Wの角速度ベクトル（青） */
  /* plot3([rL(1,:),eLV(1,:)],[rL(2,:),eLV(2,:)],[rL(3,:),eLV(3,:)],'linewidth',2,'color',[1 0.5 0]); */
  /*  Right Wheel */
  /* 右Wとボール接点での速度ベクトル（黒） */
  /* 右Wの速度ベクトル（赤） */
  /* plot3([JR(1,:),WR(1,:)],[JR(2,:),WR(2,:)],[JR(3,:),WR(3,:)],'linewidth',2,'color',[0 0 1]);       %右Wの角速度ベクトル（青） */
  /* plot3([rR(1,:),eRV(1,:)],[rR(2,:),eRV(2,:)],[rR(3,:),eRV(3,:)],'linewidth',2,'color',[1 0.5 0]); */
  /* } */
}

/* End of code generation (FingerVelocityFnc.c) */
