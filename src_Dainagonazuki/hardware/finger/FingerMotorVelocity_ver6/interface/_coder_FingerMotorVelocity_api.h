/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 * File: _coder_FingerMotorVelocity_api.h
 *
 * MATLAB Coder version            : 2.8
 * C/C++ source code generated on  : 15-Jun-2016 22:19:39
 */

#ifndef ___CODER_FINGERMOTORVELOCITY_API_H__
#define ___CODER_FINGERMOTORVELOCITY_API_H__

/* Include Files */
#include "tmwtypes.h"
#include "mex.h"
#include "emlrt.h"
#include <stddef.h>
#include <stdlib.h>
#include "_coder_FingerMotorVelocity_api.h"

/* Variable Declarations */
extern emlrtCTX emlrtRootTLSGlobal;
extern emlrtContext emlrtContextGlobal;

/* Function Declarations */
extern void FingerMotorVelocity(real_T RobotVx, real_T RobotVy, real_T RobotVr,
  real_T *MotorR, real_T *MotorL);
extern void FingerMotorVelocity_api(const mxArray * const prhs[3], const mxArray
  *plhs[2]);
extern void FingerMotorVelocity_atexit(void);
extern void FingerMotorVelocity_initialize(void);
extern void FingerMotorVelocity_terminate(void);
extern void FingerMotorVelocity_xil_terminate(void);

#endif

/*
 * File trailer for _coder_FingerMotorVelocity_api.h
 *
 * [EOF]
 */
