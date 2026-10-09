//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
// File: FingerMotorVelocity.cpp
//
// MATLAB Coder version            : 2.8
// C/C++ source code generated on  : 02-Jul-2016 02:10:13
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
// clc
// clear
// vx = 0;
// vy = 0;
// vr = 0;
// }
// % 計算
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
	if (fabs(vx) < 0.1)vx = 0.0;
	if (fabs(vy) < 0.1)vy = 0.0;
	if (fabs(vr) < 0.001)vr = 0.0;

	if (vr != 0 && fabs(vx) < 0.0001 && fabs(vy) < 0.001){
		vx -= 0.5;
	}

  double vB;
  double AVB;
  double d0;
  double d1;
  double d2;
  double d3;
  double dv0[9];
  double dv1[9];
  int i0;
  static const signed char iv0[3] = { 0, 0, 1 };

  int i1;
  double PRB[3];
  static const signed char b[3] = { 1, 0, 0 };

  double dv2[3];
  double dv3[3];
  double b_vB[3];
  double vBF;
  double B;
  double wBxy;
  double y;
  double WRO[3];
  double a;
  double wB;
  double AwB;
  double d4;
  double d5;
  double d6;
  double d7;
  static const signed char iv1[3] = { 0, 1, 0 };

  int A;
  double b_PRB[3];
  double c_PRB[3];
  int TmpL;
  int b_AVB;
  int TmpR;
  int c_AVB;
  vB = sqrt(vx * vx + vy * vy);
  AVB = 57.295779513082323 * rt_atan2d_snf(vy, vx);

  if (AVB < 0.0) {
	  AVB += 360.0;
  }


  if (AVB == 0.0) {
    AVB = 0.1;
  } else {
    if (AVB == 180.0) {
      AVB = 180.1;
    }
  }

  if (AVB == 90) {
	  AVB = 90.1;
  } else {
	  if (AVB == 270.0) {
		  AVB = 270.1;
	  }
  }




  // % 調整するパラメータ
  // {
  // vB = 0;  %ボール速度（スカラー）
  // AVB=0;
  // wRO = 1;
  // }
  // % 最初に設定するパラメータ
  // ボール半径
  // ホイール半径
  // ボール中心線（y軸）から接点CLをXY平面に写像した点までの距離
  // ボール中心線（x軸）から接点CLをXY平面に写像した点までの距離
  // ギア比
  // ロボット中心～ボール中心間距離
  // % 左ホイール接点までの位置ベクトル
  // %左ホイール接点までの位置ベクトル
  // % 左ホイール中心までの位置ベクトル
  // % 左ホイール接点から中心までの位置ベクトル
  // % 右ホイール接点までの位置ベクトル
  // %右ホイールまでの位置ベクトル
  // % 右ホイール中心までの位置ベクトル
  // % ボール速度ベクトル
  // ([cosd(AVB) -sind(AVB) 0;sind(AVB) cosd(AVB) 0;0 0 1])^-1*iVB
  // iiVB = [cosd(AAVB) -sind(AAVB) 0;sind(AAVB) cosd(AAVB) 0;0 0 1]*[1;0;0];
  // VVB = vB*iiVB;
  // % ロボット中心での回転により発生するボール速度ベクトル
  d0 = AVB;
  cosd(&d0);
  d1 = AVB;
  sind(&d1);
  d2 = AVB;
  sind(&d2);
  d3 = AVB;
  cosd(&d3);
  dv0[0] = d0;
  dv0[3] = -d1;
  dv0[6] = 0.0;
  dv0[1] = d2;
  dv0[4] = d3;
  dv0[7] = 0.0;
  for (i0 = 0; i0 < 3; i0++) {
    dv0[2 + 3 * i0] = iv0[i0];
    for (i1 = 0; i1 < 3; i1++) {
      dv1[i1 + 3 * i0] = 0.3 * dv0[i1 + 3 * i0];
    }
  }

  for (i0 = 0; i0 < 3; i0++) {
    PRB[i0] = 0.0;
    for (i1 = 0; i1 < 3; i1++) {
      PRB[i0] += dv1[i0 + 3 * i1] * (double)b[i1];
    }
  }

  d0 = AVB;
  cosd(&d0);
  d1 = AVB;
  sind(&d1);
  d2 = AVB;
  sind(&d2);
  d3 = AVB;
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

  dv3[0] = 0.0 * PRB[2] - vr * PRB[1];
  dv3[1] = vr * PRB[0] - 0.0 * PRB[2];
  dv3[2] = 0.0 * PRB[1] - 0.0 * PRB[0];
  for (i0 = 0; i0 < 3; i0++) {
    dv2[i0] = 0.0;
    for (i1 = 0; i1 < 3; i1++) {
      dv2[i0] += dv0[i0 + 3 * i1] * (double)b[i1];
    }

    b_vB[i0] = vB * dv2[i0] + dv3[i0];
  }

  vBF = norm(b_vB);

  // % ボール角速度ベクトル
  B = AVB + 90.0;
  if ((AVB + 90.0) > 360.0) {
    B = (AVB + 90.0) - 360.0;
  }

  // wBxy = vB/rB;
  wBxy = vBF / 0.11;

  //  ボール角速度ベクトルの単位ベクトル
  // WBxy = (vB/rB)*iWB; %XY平面上にあるボール角速度ベクトル
  y = vBF / 0.11;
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
    dv2[i0] = 0.0;
    for (i1 = 0; i1 < 3; i1++) {
      dv2[i0] += dv0[i0 + 3 * i1] * (double)b[i1];
    }

    WRO[i0] = y * dv2[i0];
  }

  // XY平面上にあるボール角速度ベクトル
  a = WRO[1] / 0.51031036307982869 * 0.85999031002292892;
  wB = sqrt(a * a + wBxy * wBxy);
  a = WRO[1] / 0.51031036307982869 * 0.85999031002292892;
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
  dv1[0] = d0;
  dv1[3] = -d1;
  dv1[6] = 0.0;
  dv1[1] = d2;
  dv1[4] = d3;
  dv1[7] = 0.0;
  for (i0 = 0; i0 < 3; i0++) {
    dv1[2 + 3 * i0] = iv0[i0];
    dv2[i0] = 0.0;
    for (i1 = 0; i1 < 3; i1++) {
      dv2[i0] += dv0[i0 + 3 * i1] * (double)b[i1];
    }
  }

  for (i0 = 0; i0 < 3; i0++) {
    dv3[i0] = 0.0;
    for (i1 = 0; i1 < 3; i1++) {
      dv3[i0] += dv1[i0 + 3 * i1] * dv2[i1];
    }

    WRO[i0] = wB * dv3[i0];
  }

  A = 1;
  if (B >= 180.0) {
    A = -1;
  }

  PRB[2] = WRO[2] * (double)A;

  // % 左ホイールとボール接点での速度ベクトル(左ホイールが発生させるべき速度ベクトル)VCLの導出 
  b_PRB[0] = WRO[1] * 0.084261497731763571 - PRB[2] * -0.05;
  b_PRB[1] = PRB[2] * -0.05 - WRO[0] * 0.084261497731763571;
  b_PRB[2] = WRO[0] * -0.05 - WRO[1] * -0.05;

  // % 右ホイールとボール接点での速度ベクトル(右ホイールが発生させるべき速度ベクトル)VCRの導出 
  c_PRB[0] = WRO[1] * 0.084261497731763571 - PRB[2] * -0.05;
  c_PRB[1] = PRB[2] * 0.05 - WRO[0] * 0.084261497731763571;
  c_PRB[2] = WRO[0] * -0.05 - WRO[1] * 0.05;

  // % 左ホイールの角速度ベクトルの導出
  // 角速度
  // 角速度ベクトルの単位ベクトル
  // 角速度ベクトル
  // % 左ホイールの回転数の導出
  
  TmpL = 1;
  if (vr > 0.0) {
    //TmpL = -1;
	TmpL = 3;
  }
  


  // rps
  // rps
  // rpm
  if (AVB < 45) {
    b_AVB = -1;
  } else if (225 < AVB) {
    b_AVB = -1;
  } else {
    b_AVB = 1;
  }

  *rpml = norm(b_PRB) / 0.17592918860102841 * (double)b_AVB * 5.2 * 60.0 *(double)TmpL;

  // % 右ホイールの回転数の導出
  TmpR = 1;
  if (vr < 0.0) {
    TmpR = 3;
	  //TmpR = -1;
  }
  
  // rps
  // rps
  // rpm
  if (AVB > 135) {
    c_AVB = -1;
  } else if (315 < AVB) {
    c_AVB = 1;
  } else {
    c_AVB = 1;
  }

  *rpmr = (norm(c_PRB) / 0.17592918860102841 * (double)c_AVB * 5.2 * 60.0 *
    (double)TmpR)*-1;

  // % Parameters used in the experiment
  //  kiro:APLCl,Shiro:APLCz,Midori:APLOz
  // sqrt((rB+rW)^2-PLOyz^2)
  // PLOx
  // APLOxyx = acosd((PLOxy^2+PLOz^2-PLOxyx^2)/(2*PLOxy*PLOz));
  // iV = [cosd(90-APLCl) -sind(90-APLCl) 0;sind(90-APLCl) cosd(90-APLCl) 0;0 0 1]*[1;0;0]; 
  // end
}

//
// File trailer for FingerMotorVelocity.cpp
//
// [EOF]
//
