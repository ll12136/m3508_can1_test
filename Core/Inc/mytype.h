/******************************************************************************
/// @brief
/// @copyright Copyright (c) 2017 <dji-innovations, Corp. RM Dept.>
/// @license MIT License
/// Permission is hereby granted, free of charge, to any person obtaining a copy
/// of this software and associated documentation files (the "Software"), to deal
/// in the Software without restriction,including without limitation the rights
/// to use, copy, modify, merge, publish, distribute, sublicense,and/or sell
/// copies of the Software, and to permit persons to whom the Software is furnished
/// to do so,subject to the following conditions:
///
/// The above copyright notice and this permission notice shall be included in
/// all copies or substantial portions of the Software.
///
/// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
/// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
/// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
/// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
/// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
/// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
/// THE SOFTWARE.
*******************************************************************************/

//#pragma once
#ifndef __MYTYPE__
#define __MYTYPE__

#include "stm32f4xx_hal.h"
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <stdbool.h>

/* 常用数据类型重命名，简化代码书写 */
typedef uint8_t 	u8;   /* 无符号8位  */
typedef uint16_t 	u16;  /* 无符号16位 */
typedef uint32_t 	u32;  /* 无符号32位 */

typedef int8_t 		s8;   /* 有符号8位  */
typedef int16_t 	s16;  /* 有符号16位 */
typedef int32_t		s32;  /* 有符号32位 */

typedef volatile uint8_t 	vu8;  /* 易变的(volatile)无符号8位  */
typedef volatile uint16_t 	vu16; /* 易变的(volatile)无符号16位 */
typedef volatile uint32_t 	vu32; /* 易变的(volatile)无符号32位 */

typedef volatile int8_t 	vs8;  /* 易变的(volatile)有符号8位  */
typedef volatile int16_t 	vs16; /* 易变的(volatile)有符号16位 */
typedef volatile int32_t	vs32; /* 易变的(volatile)有符号32位 */

/* 数据转换联合体：用不同格式解析同一段内存，便于角度/角速度等数据的存取 */
typedef union{
	s8 		s8_fmt[8];	// 有符号8位格式，用于角度和角速度
	u8 		u8_fmt[8];	// 无符号8位格式，用于角度和角速度
	char 	ch_fmt[8];	// 字符格式
	s16		s16_fmt[4];	// 有符号16位格式
	u16		u16_fmt[4];	// 无符号16位格式
	s32 	s32_fmt[2];	// 有符号32位格式
	u32 	u32_fmt[2];	// 无符号32位格式
	float 	f32_fmt[2];	// 单精度浮点格式
	double 	d64_fmt;	// 双精度浮点格式
}data_convert_ut;	// 用于吊臂(云台)陀螺仪数据

#endif
