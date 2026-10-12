/**
 * @file    alg_math.h
 * @brief   数学常量与工具（移植自 D:\RM\RC\drv_math）。
 *
 * 纯算法模块，无硬件依赖。属于 Control 层。
 */

#ifndef ALG_MATH_H
#define ALG_MATH_H

#include <stdint.h>
#include <math.h>
#include <float.h>

#define PI (3.14159265f)

float Math_Abs_F32(float x);
void Math_Constrain_F32(float *x, float min_value, float max_value);

#endif
