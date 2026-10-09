//
// File: FingerMotorVelocity.cpp
//
// MATLAB Coder version            : 2.8
// C/C++ source code generated on  : 17-Mar-2017 17:12:21
//

// Include Files
#include "rt_nonfinite.h"
#include "FingerMotorVelocity.h"
#include "norm.h"
#include "cosd.h"
#include "sind.h"

// Function Declarations
static double rt_atan2d_snf(double u0, double u1);

// Function Definitions

//
// Arguments    : double u0
//                double u1
// Return Type  : double
//
static double rt_atan2d_snf(double u0, double u1)
{
  double y;
  int b_u0;
  int b_u1;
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

    y = atan2((double)b_u0, (double)b_u1);
  } else if (u1 == 0.0) {
    if (u0 > 0.0) {
      y = RT_PI / 2.0;
    } else if (u0 < 0.0) {
      y = -(double)(RT_PI / 2.0);
    } else {
      y = 0.0;
    }
  } else {
    y = atan2(u0, u1);
  }

  return y;
}

//
// {
// vx = 1;
// vy = 0;
// vr = 0;
// }
// Arguments    : double vx
//                double vy
//                double vr
//                double *rpmr
//                double *rpml
// Return Type  : void
//
void FingerMotorVelocity(double vx, double vy, double vr, double *rpmr, double
  *rpml)
{
  double VM[2];
  double vM;
  double scale;
  int k;
  double absxk;
  double t;
  double AVM;
  double vB;
  double d0;
  double d1;
  double d2;
  double d3;
  double dv0[9];
  static const signed char iv0[3] = { 0, 0, 1 };

  double dv1[3];
  double VB[3];
  int i0;
  static const signed char b[3] = { 1, 0, 0 };

  static const signed char b_b[3] = { -1, 0, 0 };

  double AVB;
  double B;
  double wBxy;
  double y;
  double a;
  double wB;
  double AwB;
  double d4;
  double d5;
  double d6;
  double d7;
  static const signed char iv1[3] = { 0, 1, 0 };

  double dv2[9];
  double dv3[3];
  int A;
  double WB_idx_0;
  double WB_idx_1;
  double WB_idx_2;
  double vCL;
  double VCR[3];
  double vCR;
  double wOL;
  double wOR;
  VM[0] = -vy;
  VM[1] = vx;
  vM = 0.0;
  scale = 2.2250738585072014E-308;
  for (k = 0; k < 2; k++) {
    absxk = fabs(VM[k]);
    if (absxk > scale) {
      t = scale / absxk;
      vM = 1.0 + vM * t * t;
      scale = absxk;
    } else {
      t = absxk / scale;
      vM += t * t;
    }
  }

  vM = scale * sqrt(vM);
  AVM = 57.295779513082323 * rt_atan2d_snf(vx, -vy);

  // % 最初に設定するパラメータ
  // ボール半径
  // 実機ホイール半径
  // ボール中心線（y軸）から接点CLをXY平面に写像した点までの距離
  // ボール中心線（x軸）から接点CLをXY平面に写像した点までの距離
  // ギア比
  // プーリ比
  // ロボット中心～ボール中心距離
  // % 調整するパラメータ
  vB = vM;

  // ボール速度（スカラー）
  // ロボット回転時にロボット中心で発生する角速度
  vM = vr * 0.285;

  // ロボット回転時にボール中心で発生する速度
  // vMの単位ベクトル
  // % 左ホイール接点までの位置ベクトル
  // 左ホイール接点までの位置ベクトル
  // 傾平面の傾き
  // % 左ホイール中心までの位置ベクトル
  // % 左ホイール接点から中心までの位置ベクトル
  // % 右ホイール接点までの位置ベクトル
  // %右ホイールまでの位置ベクトル
  // % 右ホイール中心までの位置ベクトル
  // % 右ホイール接点から中心までの位置ベクトル
  // % ボール速度ベクトル
  // % ボール速度ベクトル（並進＋回転）
  d0 = AVM;
  cosd(&d0);
  d1 = AVM;
  sind(&d1);
  d2 = AVM;
  sind(&d2);
  d3 = AVM;
  cosd(&d3);
  dv0[0] = d0;
  dv0[3] = -d1;
  dv0[6] = 0.0;
  dv0[1] = d2;
  dv0[4] = d3;
  dv0[7] = 0.0;
  for (k = 0; k < 3; k++) {
    dv0[2 + 3 * k] = iv0[k];
  }

  for (k = 0; k < 3; k++) {
    dv1[k] = 0.0;
    for (i0 = 0; i0 < 3; i0++) {
      dv1[k] += dv0[k + 3 * i0] * (double)b[i0];
    }

    VB[k] = vB * dv1[k] + vM * (double)b_b[k];
  }

  vB = norm(VB);
  AVB = 57.295779513082323 * rt_atan2d_snf(VB[1], VB[0]);
  if (AVB < 0.0) {
    AVB += 360.0;
  }

  if (AVB == 90.0) {
    AVB = 90.1;
  }

  if (AVB == 270.0) {
    AVB = 270.1;
  }

  // % ボール角速度ベクトル
  B = AVB + 90.0;
  if (AVB + 90.0 > 360.0) {
    B = (AVB + 90.0) - 360.0;
  }

  wBxy = vB / 0.1075;

  // 傾平面の傾き
  //  ボール角速度ベクトルの単位ベクトル
  y = vB / 0.1075;
  d0 = B;
  cosd(&d0);
  d1 = B;
  sind(&d1);
  d2 = B;
  sind(&d2);
  d3 = B;
  cosd(&d3);
  dv0[0] = d0;
  dv0[3] = -d1;
  dv0[6] = 0.0;
  dv0[1] = d2;
  dv0[4] = d3;
  dv0[7] = 0.0;
  for (k = 0; k < 3; k++) {
    dv0[2 + 3 * k] = iv0[k];
  }

  for (k = 0; k < 3; k++) {
    dv1[k] = 0.0;
    for (i0 = 0; i0 < 3; i0++) {
      dv1[k] += dv0[k + 3 * i0] * (double)b[i0];
    }

    VB[k] = y * dv1[k];
  }

  // XY平面上にあるボール角速度ベクトル
  a = VB[1] / 0.57616085307063725 * 0.81733632697251113;
  wB = sqrt(a * a + wBxy * wBxy);
  a = VB[1] / 0.57616085307063725 * 0.81733632697251113;
  AwB = 57.295779513082323 * acos(((wBxy * wBxy + wB * wB) - a * a) / (2.0 *
    wBxy * wB));

  // WBPとWBIのなす角
  d0 = B;
  cosd(&d0);
  d1 = B;
  sind(&d1);
  d2 = B;
  sind(&d2);
  d3 = B;
  cosd(&d3);
  d4 = AwB;
  cosd(&d4);
  d5 = AwB;
  sind(&d5);
  d6 = AwB;
  sind(&d6);
  d7 = AwB;
  cosd(&d7);
  dv0[0] = d4;
  dv0[3] = 0.0;
  dv0[6] = d5;
  for (k = 0; k < 3; k++) {
    dv0[1 + 3 * k] = iv1[k];
  }

  dv0[2] = -d6;
  dv0[5] = 0.0;
  dv0[8] = d7;
  dv2[0] = d0;
  dv2[3] = -d1;
  dv2[6] = 0.0;
  dv2[1] = d2;
  dv2[4] = d3;
  dv2[7] = 0.0;
  for (k = 0; k < 3; k++) {
    dv2[2 + 3 * k] = iv0[k];
    dv1[k] = 0.0;
    for (i0 = 0; i0 < 3; i0++) {
      dv1[k] += dv0[k + 3 * i0] * (double)b[i0];
    }
  }

  for (k = 0; k < 3; k++) {
    dv3[k] = 0.0;
    for (i0 = 0; i0 < 3; i0++) {
      dv3[k] += dv2[k + 3 * i0] * dv1[i0];
    }

    VB[k] = wB * dv3[k];
  }

  // %
  A = 1;
  if (B >= 180.0) {
    A = -1;
  }

  WB_idx_0 = VB[0];
  WB_idx_1 = VB[1];
  WB_idx_2 = VB[2] * (double)A;

  // % 左ホイールとボール接点での速度ベクトル(左ホイールが発生させるべき速度ベクトル)VCLの導出 
  VB[0] = VB[1] * 0.072348116768855844 - WB_idx_2 * -0.051;
  VB[1] = WB_idx_2 * -0.061 - WB_idx_0 * 0.072348116768855844;
  VB[2] = WB_idx_0 * -0.051 - WB_idx_1 * -0.061;
  vCL = norm(VB);

  // % 右ホイールとボール接点での速度ベクトル(右ホイールが発生させるべき速度ベクトル)VCRの導出 
  VCR[0] = WB_idx_1 * 0.072348116768855844 - WB_idx_2 * -0.051;
  VCR[1] = WB_idx_2 * 0.061 - WB_idx_0 * 0.072348116768855844;
  VCR[2] = WB_idx_0 * -0.051 - WB_idx_1 * 0.061;
  vCR = norm(VCR);
  for (k = 0; k < 3; k++) {
    VB[k] /= vCL;
    VCR[k] /= vCR;
  }

  // % 左ホイールの角速度ベクトルの導出
  wOL = vCL / 0.0295;

  // 角速度
  // 角速度ベクトルの単位ベクトル
  WB_idx_0 = (VB[1] * 0.67300573738470559 - VB[2] * -0.4744186046511622) * wOL;

  // 角速度ベクトル
  // % 右ホイールの角速度ベクトルの導出
  wOR = vCR / 0.0295;

  // 角速度
  // 角速度ベクトルの単位ベクトル
  VB[0] = (VCR[1] * 0.67300573738470559 - VCR[2] * -0.4744186046511622) * wOR;

  // 角速度ベクトル
  // % 左ホイールの回転数の導出
  // rps
  // rps
  // rpm
  *rpml = wOL / 6.2831853071795862 * (WB_idx_0 / fabs(WB_idx_0)) *
    2.2222222222222223 * 60.0;

  // % 右ホイールの回転数の導出
  // rps
  // rps
  // rpm
  *rpmr = wOR / 6.2831853071795862 * (VB[0] / fabs(VB[0])) * 2.2222222222222223 *
    60.0;
}

//
// File trailer for FingerMotorVelocity.cpp
//
// [EOF]
//
