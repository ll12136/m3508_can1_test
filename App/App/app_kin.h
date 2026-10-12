/**
 * @file    app_kin.h
 * @brief   应用层：运动学命令与标定。
 */

#ifndef APP_KIN_H
#define APP_KIN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化（目前只占位）。 */
void App_Kin_Init(void);

/** 打印几何参数 + 当前关节角对应的正解末端位置。 */
void App_Kin_Dump(void);

/** 正解：给定关节角，打印末端 / 腕心坐标。 */
void App_Kin_Forward(float t1, float t2);

/** 逆解：给定末端坐标，打印两支解。 */
void App_Kin_Inverse(float x, float y);

/** 闭环自检：正解 -> 逆解 -> 正解，统计误差。 */
void App_Kin_Check(void);

/**
 * @brief 末端定位：让末端走到指定坐标 (mm)。
 *
 * 流程：逆解 -> 校验可达性与软限位 -> 选离当前位置近的支解 -> 两关节走过去。
 *
 * @return 0 = 已下发目标，1 = 不可达，2 = 解超出软限位
 */
uint8_t App_Kin_Goto(float x_mm, float y_mm);

/**
 * @brief 把一段笛卡尔直线展开成关节轨迹，**追加**到调用者的缓冲。
 *
 * 这是所有直线运动的公共内核（`kin vmove` 和 `prog` 任务层都用它）。
 *
 * 对每个插补点：
 *   1) 逆解两支，逐点检查可达性与软限位
 *   2) 选**离上一个路点最近**的支解（防止中途跳支导致末端猛跳）
 *
 * @param x0,y0       起点（mm）。传 (0,0) 时用 ref 对应的当前位置
 * @param x1,y1       终点（mm）
 * @param n_steps     插补步数（含起点；实际写入 n_steps 个点）
 * @param ref_t1,ref_t2  支解参考（上一段的末点关节角；首段传当前关节角）
 * @param out_t1,out_t2  输出缓冲（各需 n_steps 个 float）
 * @param out_cap     输出缓冲容量
 * @param out_n       输出：实际写入点数
 * @return 0 = 成功，1 = 缓冲不够，2 = 有不可达点，3 = 有解但超软限位
 */
uint8_t Kin_BuildSegment(float x0, float y0, float x1, float y1,
                         uint16_t n_steps,
                         float ref_t1, float ref_t2,
                         float *out_t1, float *out_t2,
                         uint16_t out_cap, uint16_t *out_n);

/**
 * @brief 垂直直线移动：x 不变，y 从当前位置走到 y_to。
 *
 * 做法：把直线拆成 N 段，逐段逆解，作为连续目标喂给位置环。
 * 这样末端走的是**直线**，而不是关节空间直线（那是曲线）。
 *
 * ⚠️ 中间每一点都会检查可达性与软限位，任一点不合法就整体拒绝。
 * ⚠️ 需要周期性调用 App_Kin_TaskLoop() 推进（已在 house task 里）。
 *
 * @param x_mm    保持不变的 x 坐标
 * @param y_to    目标 y 坐标
 * @param steps   分段数（建议 20~40；越大越平滑但越慢）
 * @return 0 = 已启动，1 = 参数非法或路径上有不可达点
 */
uint8_t App_Kin_VMove(float x_mm, float y_to, uint16_t steps);

/** 立即中止轨迹运动（关节停在当前位置的目标上）。 */
void App_Kin_Stop(void);

/** 是否正在走轨迹。 */
uint8_t App_Kin_IsMoving(void);

/**
 * @brief 周期推进轨迹（建议 10ms 调一次，放 house task）。
 *
 * 每调用一次就向位置环下发下一个路点。
 */
void App_Kin_TaskLoop(void);

/** 打印轨迹状态。 */
void App_Kin_TrajStatus(void);

/**
 * @brief 设置关节角转向符号（只取 ±1）。
 *
 * 用途：`S2` 的符号无法从折叠位推出，只能实测——发现"小臂展开方向
 * 和正解预测相反"时，把对应符号翻过来即可。
 */
void App_Kin_SetSigns(float s1, float s2);

/**
 * @brief 设置几何参数（现场标定）。
 * @param l1,l2,l3          连杆长度 mm
 * @param t1_off_deg        折叠位大臂绝对角（度）
 * @param phi_off_deg       折叠位小臂相对大臂的角（度）
 * @return 0 = 成功，1 = 参数非法
 */
uint8_t App_Kin_Set(float l1, float l2, float l3,
                    float t1_off_deg, float phi_off_deg);

#ifdef __cplusplus
}
#endif

#endif /* APP_KIN_H */
