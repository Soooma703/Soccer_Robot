//
// File: FingerMotorVelocity.cpp
//
// MATLAB Coder version            : 2.8
// C/C++ source code generated on  : 26-Jul-2017 08:36:49
//

// Include Files
#include "rt_nonfinite.h"
#include "FingerMotorVelocity.h"
#include "norm.h"

// Function Definitions

//
// % 初期パラメータ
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
  double wBx;
  double wBy;
  double WB_idx_2;
  double VCL[3];
  double VCR[3];

  // 実験用ロボットホイール半径
  // 試合用ボール半径
  // musashi150中心からボール中心間距離
  // Musashi150のホイール配置(20170725)
  // ギア比
  // % Musashi150からの入力パラメータ
  // % 運動学への入力パラメタ―タに変換
  // ボール速度（スカラー）
  // % ホイール接点までの位置ベクトル
  // %右ホイールまでの位置ベクトル
  // % Ω平面に対する法線ベクトル
  // % ボール角速度ベクトル
  wBx = vx / -0.108;
  wBy = -(-vy + 0.285 * -vr) / -0.108;
  WB_idx_2 = (-0.0 * wBx - 0.00883946 * wBy) / 0.0062280799999999996;

  // % 接点での速度ベクトル
  VCL[0] = wBy * 0.0721 - WB_idx_2 * -0.0508;
  VCL[1] = WB_idx_2 * -0.0613 - wBx * 0.0721;
  VCL[2] = wBx * -0.0508 - wBy * -0.0613;
  VCR[0] = wBy * 0.0721 - WB_idx_2 * -0.0508;
  VCR[1] = WB_idx_2 * 0.0613 - wBx * 0.0721;
  VCR[2] = wBx * -0.0508 - wBy * 0.0613;

  //カーペットの状況に応じて変えるゲインを設定しました20180503tominaga
  double gain_fingerv = 1.00;

  *rpml = gain_fingerv*(norm(VCL) / 0.0295 / 6.2831853071795862 * (VCL[2] / fabs(VCL[2])) *
	  9.6 * 60.0);

  *rpmr = gain_fingerv*(norm(VCR) / 0.0295 / 6.2831853071795862 * (VCR[2] / fabs(VCR[2])) *
	  9.6 * 60.0);

  return;
}

//
// File trailer for FingerMotorVelocity.cpp
//
// [EOF]
//
