//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
// File: FingerMotorVelocity.cpp
//
// MATLAB Coder version            : 2.8
// C/C++ source code generated on  : 01-Jul-2016 15:56:42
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
// ロボットの速度,速度の角度を入力として与える。出力はフィンガーの回転数。
// Arguments    : double RobotVx
//                double RobotVy
//                double RobotVr
//                double *MotorR
//                double *MotorL
// Return Type  : void
//
void FingerMotorVelocity(double RobotVx, double RobotVy, double RobotVr, double *
  MotorR, double *MotorL)
{
  double vy;
  double vB;
  double AVB;
  double B;
  double wBxy;
  double y;
  double d0;
  double d1;
  double d2;
  double d3;
  double dv0[9];
  int i0;
  static const signed char iv0[3] = { 0, 0, 1 };

  double dv1[3];
  double WBxy[3];
  int i1;
  static const signed char b[3] = { 1, 0, 0 };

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
  double WB_idx_2;
  double WB[3];
  double b_WB[3];
  int b_AVB;
  int c_AVB;

  // RobotVx = 0;
  // RobotVy = 0;
  // RobotVr = 1;
  // % 最初に設定するパラメータ
  // ボール半径
  // ホイール半径
  // ボール中心線（y軸）から接点CLをXY平面に写像した点までの距離
  // ボール中心線（x軸）から接点CLをXY平面に写像した点までの距離
  // ギア比
  // ロボットとボールとの距離
  vy = RobotVy + 0.286 * RobotVr;
  vB = sqrt(RobotVx * RobotVx + vy * vy);

  // ボールの各度
  AVB = rt_atan2d_snf(RobotVx, -vy) * 57.295779513082323;

  // ボールの速度の角度
  if (AVB < 0.0) {
    AVB += 360.0;
  }

  if (AVB == 90 || AVB == 270){
	  AVB += 0.1;
  }

  if (vB == 0.0) {
    //  速度が0だったら回さない
    *MotorR = 0.0;
    *MotorL = 0.0;
  } else {
    //  速度があれば回す
    //     %% 左ホイール接点までの位置ベクトル
    // %左ホイール接点までの位置ベクトル
    //     %% 右ホイール接点までの位置ベクトル
    // %右ホイールまでの位置ベクトル
    //     %% ボール角速度ベクトル
    B = AVB + 90.0;
    if (AVB + 90.0 > 360.0) {
      B = (AVB + 90.0) - 360.0;
    }

    wBxy = vB / 0.11;

    //  ボール角速度ベクトルの単位ベクトル
    y = vB / 0.11;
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
    for (i0 = 0; i0 < 3; i0++) {
      dv0[2 + 3 * i0] = iv0[i0];
    }

    for (i0 = 0; i0 < 3; i0++) {
      dv1[i0] = 0.0;
      for (i1 = 0; i1 < 3; i1++) {
        dv1[i0] += dv0[i0 + 3 * i1] * (double)b[i1];
      }

      WBxy[i0] = y * dv1[i0];
    }

    // XY平面上にあるボール角速度ベクトル
    a = WBxy[1] / 0.56518263805321123 * 0.82496580877222592;
    wB = sqrt(a * a + wBxy * wBxy);
    a = WBxy[1] / 0.56518263805321123 * 0.82496580877222592;
    AwB = 57.295779513082323 * acos(((wBxy * wBxy + wB * wB) - a * a) / (2.0 *
      wBxy * wB));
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
    for (i0 = 0; i0 < 3; i0++) {
      dv0[1 + 3 * i0] = iv1[i0];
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
    for (i0 = 0; i0 < 3; i0++) {
      dv2[2 + 3 * i0] = iv0[i0];
      dv1[i0] = 0.0;
      for (i1 = 0; i1 < 3; i1++) {
        dv1[i0] += dv0[i0 + 3 * i1] * (double)b[i1];
      }
    }

    for (i0 = 0; i0 < 3; i0++) {
      dv3[i0] = 0.0;
      for (i1 = 0; i1 < 3; i1++) {
        dv3[i0] += dv2[i0 + 3 * i1] * dv1[i1];
      }

      WBxy[i0] = wB * dv3[i0];
    }

    A = 1;
    if (B >= 180.0) {
      A = -1;
    }

    WB_idx_2 = WBxy[2] * (double)A;

    //     %% 左ホイールとボール接点での速度ベクトル(左ホイールが発生させるべき速度ベクトル)VCLの導出 
    WB[0] = WBxy[1] * 0.0773611659684625 - WB_idx_2 * -0.053;
    WB[1] = WB_idx_2 * -0.0575 - WBxy[0] * 0.0773611659684625;
    WB[2] = WBxy[0] * -0.053 - WBxy[1] * -0.0575;

    //     %% 右ホイールとボール接点での速度ベクトル(右ホイールが発生させるべき速度ベクトル)VCRの導出 
    b_WB[0] = WBxy[1] * 0.0773611659684625 - WB_idx_2 * -0.053;
    b_WB[1] = WB_idx_2 * 0.0575 - WBxy[0] * 0.0773611659684625;
    b_WB[2] = WBxy[0] * -0.053 - WBxy[1] * 0.0575;

    //     %% 左ホイールの回転数の導出
    // rps
    // rps
    // rpm
    //     %% 右ホイールの回転数の導出
    // rps
    // rps
    // rpm
    if (AVB > 227.33202368162307) {
      b_AVB = -1;
    } else if (47.33202368162307 > AVB) {
      b_AVB = -1;
    } else {
      b_AVB = 1;
    }

    *MotorR = norm(b_WB) / 0.17592918860102841 * (double)b_AVB * 9.6 * 60.0;
    if (AVB < 137.33202368162307) {
      c_AVB = 1;
    } else if (317.33202368162307 < AVB) {
      c_AVB = 1;
    } else {
      c_AVB = -1;
    }

    *MotorL = norm(WB) / 0.17592918860102841 * (double)c_AVB * 9.6 * 60.0;
  }
}

//
// File trailer for FingerMotorVelocity.cpp
//
// [EOF]
//
