/**
 * @file    app_prog.h
 * @brief   应用层：夹取任务层（6 点位 + 可配置途经点路径）。
 *
 * 一条命令跑完整个夹取流程。每个点位在 `app_prog_data.c` 里配一条
 * "途经点列表"，运动顺序：
 *
 *     当前位置 --(直线)--> 途经点1 --> 途经点2 --> ... --> 抓取点
 *                                                        然后停稳、动夹爪
 *
 * 用途：从 A 到 C 必须经过 B 上方才能避开干涉时，把 B 配成途经点即可。
 *
 * ⚠️ 途经点是"经过"不是"停"（连续走），只有抓取点才停下。
 */

#ifndef APP_PROG_H
#define APP_PROG_H

#include <stdint.h>

#include "app_prog_data.h"   /* Struct_Prog_Pnt */

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化（只打印点位数量，不做动作）。 */
void App_Prog_Init(void);

/**
 * @brief 跑第 index 个点位（0 ~ PROG_POINT_COUNT-1）。
 *
 * 执行前会先**整体校验**所有路径（可达性 + 软限位），
 * 任一点不合法就拒绝执行、不动机器。
 *
 * @return 0 = 已启动，1 = 正在跑（需先 stop），2 = 前置条件不满足，
 *         3 = 路径校验失败，4 = 索引非法
 */
uint8_t App_Prog_Run(uint8_t index);

/** 依次跑完所有 enabled 的点位。 */
uint8_t App_Prog_RunAll(void);

/**
 * @brief 空跑校验：只算逆解和软限位，**不动机器**。
 * @return 0 = 全部通过，1 = 有路径不合法（会打印是哪个点哪一步）
 */
uint8_t App_Prog_DryRun(void);

/**
 * @brief 走一条**临时路径**：按给定的坐标列表走一遍。
 *
 * 用途：作业动作的"机械臂走位"阶段（复位折叠 / 0x02 立起）。
 *
 * ★ 这条路径不属于 s_legs[]，而且**不挂任何舵机动作** ——
 *   这就是"复位/立起不可能触发抓取"的保证。
 *
 * @param pts  坐标数组
 * @param n    点数（1 ~ PROG_MAX_WP）
 * @return 0 = 已启动，1 = 拒绝（正忙 / 不可达 / 参数为空）
 */
uint8_t App_Prog_RunPath(const Struct_Prog_Pnt *pts, uint8_t n);

/** 立即中止（清队列、停轨迹、关节保持当前位置）。 */
void App_Prog_Stop(void);

/** 是否正在执行。 */
uint8_t App_Prog_IsRunning(void);

/**
 * @brief 周期推进（10ms，放 house task）。
 *
 * 状态机：IDLE -> MOVE_LEG -> SETTLE -> GRIP -> DWELL -> 下一条腿 / DONE
 */
void App_Prog_TaskLoop(void);

/**
 * @brief 上一次运行是否**正常跑完**（不是被中止）。
 *
 * ⚠️ 判断"到位了没"必须用这个 + App_Prog_IsRunning()：
 *    只看到 IsRunning()==0 就当成成功，会把"电机失能/超时中止"
 *    误报为"完成"。踩过这个坑。
 */
uint8_t App_Prog_LastOk(void);

/** 打印程序状态：所有点位的坐标、路径、使能情况、当前进度。 */
void App_Prog_Dump(void);

/** 打印单个点位的详情。 */
void App_Prog_DumpPoint(uint8_t index);

#ifdef __cplusplus
}
#endif

#endif /* APP_PROG_H */
