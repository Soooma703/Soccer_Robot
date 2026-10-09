/*
 * File: _coder_FingerMotorVelocity_api.h
 *
 * MATLAB Coder version            : 2.8
 * C/C++ source code generated on  : 17-Mar-2017 17:12:21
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
extern void FingerMotorVelocity(real_T vx, real_T vy, real_T vr, real_T *rpmr,
  real_T *rpml);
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
