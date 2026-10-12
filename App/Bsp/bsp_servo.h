/**
 * @file    bsp_servo.h
 * @brief   BSP 层：舵机 PWM 输出（TIM1，3 通道）。
 *
 * 硬件配置（CubeMX 已配好，本模块只负责启动和设置脉宽）：
 *   TIM1 时钟 168MHz，Prescaler=167 -> 1MHz 计数，即 1 个计数 = 1us
 *   Period=19999 -> 周期 20000us = 20ms -> **50Hz 标准舵机频率**
 *   => Compare 值就是脉宽（微秒），直接可用，不用换算
 *
 * 通道分配：
 *   CH1 (PE9)  = 夹爪
 *   CH2 (PE11) = 夹爪
 *   CH3 (PE13) = **腕关节**（控制末端水平）
 *
 * ⚠️ 上电安全：Bsp_Servo_Init() 会用每个通道的 Center_Us（默认 1500us）
 *    作为初始脉宽，避免上电瞬间舵机猛冲到极限位置。
 */

#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 舵机通道编号。 */
typedef enum
{
    BSP_SERVO_CH1 = 0,   /* PE9  - **腕关节**（270 度）*/
    BSP_SERVO_CH2 = 1,   /* PE11 - 夹爪 */
    BSP_SERVO_CH3 = 2,   /* PE13 - 夹爪 */
    BSP_SERVO_COUNT = 3
} Enum_Bsp_Servo;

/**
 * @brief 启动 TIM1 的三个 PWM 通道，并把所有舵机置到中位脉宽。
 *
 * 前提：main() 里已经跑过 MX_TIM1_Init()。
 */
void Bsp_Servo_Init(void);

/**
 * @brief 预装载三个通道的脉宽，**必须在 Bsp_Servo_Init() 之前**调用。
 *
 * 为什么要它：
 *   `Bsp_Servo_Init()` 会把 PWM 启到中位（1500us）再启动 —— 对未知姿态
 *   是安全的。但如果上电的**目标**姿态不是中位，舵机会先动到中位、
 *   再被序列拉到目标，看起来就是"刚上电来回摆一下"。
 *
 *   先调本函数把目标值写进 compare，`Bsp_Servo_Init()` 启动 PWM 时
 *   直接输出目标脉冲，舵机一步到位、不经过中位。
 *
 * @param us  3 个通道的目标脉宽（us），按 Enum_Bsp_Servo 下标。
 *            传 NULL = 保持中位（等价于不调用）。
 */
void Bsp_Servo_InitPreload(const uint16_t *us);

/**
 * @brief 预装载三个通道的**角度**（度），必须在 Bsp_Servo_Init() 之前调用。
 *
 * 和 Bsp_Servo_InitPreload 等价，只是口径换成角度 —— 现在全工程统一用角度。
 *
 * @param deg  3 个通道的目标角度（度），按 Enum_Bsp_Servo 下标。NULL = 保持中位。
 */
void Bsp_Servo_InitPreloadDeg(const float *deg);

/**
 * @brief 打印三通道当前的**实际脉宽**（不改任何东西）。
 * 上电诊断用：看看"预装载给的值"和"动作写的值"到底差没差。
 */
void Bsp_Servo_DumpPulse(const char *tag);

/**
 * @brief 直接设置脉宽（微秒）。会自动限幅到该通道的 [Min_Us, Max_Us]。
 * @return 0 = 成功，1 = 通道号非法
 */
uint8_t Bsp_Servo_SetPulse(Enum_Bsp_Servo ch, uint16_t pulse_us);

/** 读回当前脉宽（微秒）。 */
uint16_t Bsp_Servo_GetPulse(Enum_Bsp_Servo ch);

/**
 * @brief 按角度设置（度）。0 度对应 Min_Us，Range_Deg 度对应 Max_Us。
 *
 * ⚠️ 这只是"线性映射"，不代表舵机真实角度 ——
 *    真实对应关系要靠实测标定（见 SetRange）。
 */
uint8_t Bsp_Servo_SetAngle(Enum_Bsp_Servo ch, float deg);

/** 读回按角度算出的值（度）。 */
float Bsp_Servo_GetAngle(Enum_Bsp_Servo ch);

/**
 * @brief 设置脉宽范围和对应的角度行程（现场标定用）。
 *
 * 典型值：
 *   270 度舵机: min=500us, max=2500us, range=270
 *   180 度舵机: min=500us, max=2500us, range=180
 *   有些舵机只吃 1000~2000us，范围要按实际填。
 *
 * ⚠️ 填错可能让舵机堵转烧毁，务必查手册或用小范围试。
 */
uint8_t Bsp_Servo_SetRange(Enum_Bsp_Servo ch, uint16_t min_us, uint16_t max_us,
                           float range_deg);

/** 设置中位脉宽（上电初值 + 参考点）。 */
uint8_t Bsp_Servo_SetCenter(Enum_Bsp_Servo ch, uint16_t center_us);

/** 把舵机回到中位脉宽。 */
void Bsp_Servo_CenterAll(void);

/** 打印所有通道的配置和当前值（给命令行用）。 */
void Bsp_Servo_Dump(void);

/** 通道名（"CH1" ... "CH3"）。越界返回 "?"。 */
const char *Bsp_Servo_Name(Enum_Bsp_Servo ch);

#ifdef __cplusplus
}
#endif

#endif /* BSP_SERVO_H */
