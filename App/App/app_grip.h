/**
 * @file    app_grip.h
 * @brief   应用层：夹爪控制（前爪 CH2 + 后爪 CH3）。
 *
 * 机构：一个前爪、一个后爪，相对运动夹住物体。
 *       两个舵机由**同一条命令**驱动（夹取 / 松手），不区分前后。
 *
 * ⚠️ 两个爪是相对运动的 -> 舵机转向很可能**相反**（一个顺时针夹紧，
 *    另一个逆时针夹紧）。所以每个通道有独立的 Dir（±1）和角度位置。
 *
 * 所有脉宽都做成**可现场标定**（`grip cfg`），不用改代码重烧。
 */

#ifndef APP_GRIP_H
#define APP_GRIP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 夹爪动作。 */
typedef enum
{
    APP_GRIP_OPEN  = 0,   /* 松手（张开，用 open_deg） */
    APP_GRIP_CLOSE = 1,   /* 夹取（闭合） */
    APP_GRIP_OPEN_LOOSE = 2  /* ★ **松开**（用 loose_deg，比 OPEN 更开）*/
} Enum_App_Grip;

/** 初始化：启动后停在"张开"位置（安全，不会夹住东西）。 */
void App_Grip_Init(void);

/** 执行动作。 */
void App_Grip_Do(Enum_App_Grip action);

/** 读回当前动作。 */
Enum_App_Grip App_Grip_Get(void);

/**
 * @brief 配置一个爪的位置（现场标定）。
 *
 * @param ch          0 = 前爪(CH2)，1 = 后爪(CH3)
 * @param open_deg    "松手"时的角度（度）
 * @param close_deg   "夹取"时的角度（度）
 * @return 0 = 成功，1 = 参数非法
 */
uint8_t App_Grip_SetPos(uint8_t ch, float open_deg, float close_deg);

/** 读回配置。任一指针可为 NULL。 */
void App_Grip_GetPos(uint8_t ch, float *open_deg, float *close_deg);

/* ==================================================================
 * ★ **松开位**（open-loose）
 * ------------------------------------------------------------------
 * 第二种张开角度。现有的 `APP_GRIP_OPEN` **不适用所有地方**，
 *   某些抓取点需要张得更开。两者**独立**，互不影响。
 *
 *   一个字节级提示：它跟 OPEN 一样**两个爪一起动**（用各自的 loose_deg）。
 * ================================================================== */

/** 启动"松开"（两个爪一起，各自用 loose_deg）。 */
void App_Grip_DoLoose(void);

/** 该通道的松开角度（度）。 */
float App_Grip_LooseDeg(uint8_t ch);

/**
 * @brief 标定松开位。
 * @param ch         0 = 前爪(CH2)，1 = 后爪(CH3)
 * @param loose_deg  松开角度（度，0~270）
 * @return 0 = 成功，1 = 参数非法
 */
uint8_t App_Grip_SetLoose(uint8_t ch, float loose_deg);

/** 读回松开位。 */
void App_Grip_GetLoose(uint8_t ch, float *loose_deg);

/* ==================================================================
 * 拍打（tap）
 * ------------------------------------------------------------------
 * 动作序列：**张开 -> 打到 strike_deg -> 回位张开**
 *
 * ⚠️ **只用前爪（CH2）** —— 后爪收起不用，全程不参与。
 *    这也是它不能用 App_Grip_Do() 的原因（那个会把两个爪一起动）。
 *
 * 用途：把东西拍下去 / 拍平 / 敲一下。
 * 与夹取的区别：夹取是"保持在某个角度"，
 * 拍打是"过去一下又回来"。
 *
 * ⚠️ **非阻塞**：`App_Grip_Tap()` 只启动，不等它跑完。
 *    调用方用 `App_Grip_TapBusy()` 查是否还在拍；
 *    或者在周期任务里调 `App_Grip_TaskLoop()` 推进时序。
 * ================================================================== */

/** 启动一次拍打（**只动前爪 CH2**）。已在拍的话不重复启动。 */
void App_Grip_Tap(void);

/** 1 = 拍打还在进行中。 */
uint8_t App_Grip_TapBusy(void);

/** 推进拍打时序（每 10ms 调一次）。没在拍时零开销。 */
void App_Grip_TaskLoop(void);

/**
 * @brief 标定拍打位置。
 * @param ch          0 = 前爪(CH2)，1 = 后爪(CH3)
 *                    （拍打只用 ch0；ch1 保留但不参与）
 * @param strike_deg  拍下去的角度（度，0~270）
 * @return 0 = 成功，1 = 参数非法
 */
uint8_t App_Grip_SetStrike(uint8_t ch, float strike_deg);

/** 读回拍打位置。 */
void App_Grip_GetStrike(uint8_t ch, float *strike_deg);

/* ==================================================================
 * 角度访问器（供其它模块引用）
 * ------------------------------------------------------------------
 * ★ 为什么要有它们：
 *   以前 app_do.c 的上电/复位步骤里**写死**了夹爪角度
 *   （前爪 175.5度、后爪 54度），而本文件的 s_grip[] 又有一份
 *   —— **同一个物理位置有两份数据**，改一处另一处不跟。
 *   现在全部改成调这里取值，只有一份真相。
 * ================================================================== */

/** 该通道当前该用的"松手/收起"角度。
 *  use_it=1 -> open_deg；use_it=0 -> retract_deg。 */
float App_Grip_RestDeg(uint8_t ch);

/** 该通道的"夹取"角度。 */
float App_Grip_CloseDeg(uint8_t ch);

/** 1 = 该通道参与夹取/拍打；0 = 收起不用。 */
uint8_t App_Grip_IsUsed(uint8_t ch);

/** 前爪当前应该停在的位置（张开位）。供 app_do 的上电步骤用。 */
float App_Grip_FrontRestDeg(void);

/** 让**前爪**回到 grip off 姿态（只动前爪）。 */
void App_Grip_FrontRelease(void);

/** 打印夹爪状态与标定值。 */
void App_Grip_Dump(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_GRIP_H */
