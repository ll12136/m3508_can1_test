#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/*
 * ===== 整机标定参数（唯一来源，勿在多处重复定义）=====
 * app_main.c 与 arm_system.c 都必须用这里的同一套标定，
 * 否则会出现「有的动作方向正、有的动作方向反」这种极难排查的问题。
 */

/*
 * 电机方向标定（本机实测）：
 * 本机上 C620 的“正电流”对应机械视角的反方向，与期望方向相反，
 * 因此用 -1 把方向取反。更换电机/电调/接线后若方向又不对，只改这一个宏。
 */
#define MOTOR_DIRECTION_SIGN (-1)

/*
 * 大臂转子计数 → 最终输出轴角度的换算（两级减速）：
 *   M3508 内置减速箱            3591:187 ≈ 19.203 : 1
 *   输出轴外接 36 行星减速组     14 : 1     ← 已由 5.2:1 更换为 14:1
 *   总减速比                    ≈ 268.84 : 1
 *   最终输出轴一圈 ≈ 8192 × 19.203 × 14 ≈ 2202378 个转子编码计数
 *   → 最终输出轴 1 度 ≈ 6118 个转子计数
 * （换减速组时只需要改这一个数：5.2:1 时是 2272。）
 */
#define MOTOR_COUNTS_PER_OUTPUT_DEG 6118L

/*
 * 把「朝正方向的输出轴角度(度)」换算成带方向的转子计数偏移。
 * 例：ARM_OFFSET_FROM_DEG(80) = -1 × 80 × 6118 = -489440
 */
#define ARM_OFFSET_FROM_DEG(deg) \
    ((int32_t)(MOTOR_DIRECTION_SIGN) * (int32_t)(deg) * (int32_t)(MOTOR_COUNTS_PER_OUTPUT_DEG))

/*
 * ===== 舵机（接在 C 板的 7 路 PWM 接口上）=====
 * PWM 通道与引脚（来自《RoboMaster 开发板 C 型用户手册》第 18 页）：
 *   TIM1_CH1 = PE9    TIM1_CH2 = PE11   TIM1_CH3 = PE13   TIM1_CH4 = PE14
 *   TIM8_CH1 = PC6    TIM8_CH2 = PI6    TIM8_CH3 = PI7
 * ⚠ 注意 TIM8_CH2 / TIM8_CH3 用的是 PI6 / PI7 这组复用，
 *   不是常见的 PC7 / PC8（C 板上 PC7 给了 DCMI_D1、PC8 给了 TIM3_CH3）。
 *
 * ⚠ 这 7 路接口由电源网络 VCC_5V_M 供电（24V 经板载降压得到），
 *   只用 USB 给 C 板供电时舵机不会动，必须接电池/24V。
 *
 * 协议：标准航模舵机 50Hz，脉宽 0.5~2.5ms 对应 0~180°（中位 1.5ms）。
 */
#define APP_SERVO_ENABLED 1
/* 实际接了几个舵机（动作表按这个数量写目标角度） */
#define APP_SERVO_COUNT 3U
#define APP_SERVO_PWM_FREQ_HZ 50U
/* 上电时所有通道先输出这个脉宽，避免舵机乱甩 */
#define APP_SERVO_PULSE_NEUTRAL_US 1500U
/* 角度平滑速度：千分之一度 / 每 1ms 控制周期。
 * 500 = 0.5度/ms = 500度/秒（舵机本身一般也就 300~600度/秒，
 * 所以这里主要起「不要瞬间跳变」的作用，实际速度由舵机自己决定）。
 * ⚠ 千万不要在代码里写成 step = 本值/1000 这种整数除法 —— 会得到 0，
 *   表现就是「改了目标角度舵机却一直不动」。内部统一用千分之一度运算。 */
#define APP_SERVO_SLEW_MILLIDEG_PER_TICK 500L

/*
 * ===== 串口分配 =====
 * 命令输入用的串口：
 *   1 = USART1（PB7=RX / PA9=TX，C 板丝印 “UART2”）
 *   6 = USART6（PG9=RX / PG14=TX，C 板丝印 “UART1”）
 * 现场实际接的是 USART6，所以这里填 6。
 * 注意：命令输入占了哪个串口，X42 小臂就不能再用它。
 */
#define APP_COMMAND_UART 6

/*
 * 小臂 X42 步进轴是否启用。
 * 【已停用】小臂已改成第二个 M3508（挂在 CAN1，电调 ID2），不再用 X42 步进。
 * 保留这套代码是为了以后要退回步进方案时能直接打开。
 */
#define APP_STEPPER_ENABLED 0

/*
 * ===== X42S 小臂标定（步进 + 外接 36 行星 14:1）=====
 * X42S 出厂默认：16 细分 → 3200 个脉冲 = 电机一圈（手册 1.5 / 5.6.2）
 * 通讯默认：115200 8N1、地址 1、固定校验 0x6B（手册 5.1）
 * 位置命令/位置反馈的单位都是 0.1°（电机侧，手册 5.3.x / 5.5.13）
 *
 * 外接 36 行星减速组 14:1 ⇒ 小臂输出轴转 1 圈 = 电机转 14 圈
 *   输出轴 1° = 电机 14° = 140 个 0.1° 单位   （UART 位置命令用，精确）
 *   输出轴 1° = 3200 × 14 / 360 ≈ 124 个脉冲  （STEP/DIR 用，有取整误差）
 */
#define X42_STEPS_PER_MOTOR_REV 3200L
#define X42_GEAR_RATIO          14L
#define X42_MOTOR_TENTHS_PER_OUTPUT_DEG (10L * X42_GEAR_RATIO)
#define X42_STEPS_PER_OUTPUT_DEG ((X42_STEPS_PER_MOTOR_REV * X42_GEAR_RATIO) / 360L)

/* 小臂「朝正方向的输出轴角度(度)」→ X42 电机的 0.1° 位置单位 */
#define ARM_FOREARM_TENTHS_FROM_DEG(deg) \
    ((int32_t)(deg) * (int32_t)X42_MOTOR_TENTHS_PER_OUTPUT_DEG)

/*
 * X42 位置反馈符号标定。
 * 正常情况下位置读数变大 = 电机朝「方向 00」转，两者一致，闭环自动收敛。
 * 万一实测发现小臂整体朝反方向跑（读数符号与运动方向相反），
 * 把这里改成 (-1)，让读数和方向一起翻过来即可，不用改别的。
 * 另一种做法是改 X42 自己的「5.6.8 修改电机运动正方向」。
 */
#define X42_FEEDBACK_SIGN (1)

/*
 * ===== 小臂（第二个 M3508，同在 CAN1 上，电调 ID2）=====
 * 减速比：M3508 内置 3591:187 ≈ 19.203:1 + 外接 36 行星 5.2:1 ≈ 99.86:1
 *   小臂输出轴一圈 ≈ 8192 × 19.203 × 5.2 ≈ 818026 个转子计数
 *   → 小臂输出轴 1 度 ≈ 2272 个转子计数
 * ⚠ 大臂换成 14:1 后是 6118，两个轴不一样，千万别混用。
 */
#define FOREARM_COUNTS_PER_OUTPUT_DEG 2272L

/* 小臂方向标定：与小臂的实际装配方向有关；若小臂整体跑反，把这里改成 (1) */
#define MOTOR_FOREARM_DIRECTION_SIGN (-1)

/* 小臂「朝正方向的输出轴角度(度)」→ 该电机的转子计数偏移 */
#define ARM_FOREARM_OFFSET_FROM_DEG(deg) \
    ((int32_t)(MOTOR_FOREARM_DIRECTION_SIGN) * (int32_t)(deg) * \
     (int32_t)(FOREARM_COUNTS_PER_OUTPUT_DEG))

#endif
