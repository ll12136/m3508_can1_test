#ifndef CAN_PORT_H
#define CAN_PORT_H

#include <stdbool.h>
#include <stdint.h>
#include "can.h"

/* C620：控制帧 0x200 一帧同时带 4 个电机的电流，ID1~ID4 各占 2 字节；
 * 电调 ID n 的反馈帧为 0x200 + n，即 0x201、0x202…… */
#define MOTOR_COMMAND_ID       0x200U
#define MOTOR_FEEDBACK_ID_BASE 0x201U   /* 电调 ID1 的反馈帧 */
#define MOTOR_FEEDBACK_ID_STEP 1U       /* 每加一个电调 ID，反馈帧 +1 */

/* 放行 0x200~0x207 反馈帧的过滤器，并启动 CAN1 和相关中断。 */
bool CAN_PortStart(void);
/* 一帧 0x200 同时下发两个电机的电流：
 *   DATA[0..1] = 大臂（电调 ID1）
 *   DATA[2..3] = 小臂（电调 ID2）
 *   其余 4 字节保持 0 */
bool CAN_SendMotorCurrent(int16_t arm_current, int16_t forearm_current);
/* 中止三个硬件发送邮箱中的旧请求，防止断线恢复后重发旧的非零命令。 */
void CAN_AbortPendingMotorCommands(void);

#endif
