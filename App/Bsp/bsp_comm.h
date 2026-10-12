/**
 * @file    bsp_comm.h
 * @brief   板级驱动：香橙派指令帧收发（USART6）。
 *
 * ==================================================================
 * 协议（★ 帧头/帧尾是占位值，定了改宏即可）
 * ------------------------------------------------------------------
 * 接收帧（香橙派 -> 机械臂，6 字节）：
 *
 *     偏移  长度  字段    说明
 *     0     1     HEAD    帧头（默认 0xAA）
 *     1     1     CMD     命令 ID
 *     2     3     ARG     参数 3 字节（含义待定，先原样带出来）
 *     5     1     TAIL    帧尾（默认 0x55）
 *
 * 回应帧（机械臂 -> 香橙派，4 字节）：
 *
 *     偏移  长度  字段    说明
 *     0     1     HEAD    帧头
 *     1     1     STATUS  状态码
 *     2     1     CMD     回显命令 ID
 *     3     1     TAIL    帧尾
 *
 * ==================================================================
 * 职责边界
 * ------------------------------------------------------------------
 * 本模块**只做字节流 <-> 帧**，不含任何业务语义：
 *   - 中断只往环形缓冲塞字节（在 bsp_serial.c 里）
 *   - 本模块在**任务上下文**逐字节取出来做解析
 *   - 解析出合法帧 -> 放进队列，等应用层取
 *
 * 业务（命令 ID 对应什么动作）在 app_comm.c / app_comm_data.c 里。
 */

#ifndef BSP_COMM_H
#define BSP_COMM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 协议常量 ---- */

#define COMM_FRAME_HEAD     0xAAU   /* ★ 占位帧头，待定 */
#define COMM_FRAME_TAIL     0x55U   /* ★ 占位帧尾，待定 */

#define COMM_PAYLOAD_LEN    4U      /* 帧内载荷长度（CMD + 3 字节 ARG）*/
#define COMM_FRAME_LEN      6U      /* 完整帧长度（HEAD+PAYLOAD+TAIL）*/
#define COMM_RESP_LEN       4U      /* 回应帧长度 */

/** 解析后帧队列深度。任务 5ms 跑一次，深度 8 足够。 */
#define COMM_RX_QUEUE_LEN   8U

/* ---- 初始化 ---- */

/** 初始化（启动 USART6 接收）。在 Bsp_Serial6_Init() 之后调用。 */
void Bsp_Comm_Init(void);

/** 启动 USART6 接收（Bsp_Serial6_StartRx 的语义包装）。 */
void Bsp_Comm_StartRx(void);

/* ---- 接收 ---- */

/**
 * @brief 驱动帧解析：把 USART6 收到的字节逐个喂给解析状态机。
 *
 * 由 App_Comm_TaskLoop() 周期调用。内部有"每轮最多处理 N 字节"的上限，
 * 避免某次突发把任务卡住。
 *
 * @return 本次新解析出的合法帧数
 */
uint8_t Bsp_Comm_Poll(void);

/**
 * @brief 取一个已解析的帧。
 * @param payload4  输出：4 字节载荷（CMD + ARG3）。可为 NULL。
 * @param cmd_id    输出：命令 ID（payload[0]）。可为 NULL。
 * @return 1 = 取到，0 = 队列空
 */
int Bsp_Comm_RxPop(uint8_t *payload4, uint8_t *cmd_id);

/* ---- 发送 ---- */

/**
 * @brief 发一个 4 字节回应帧。
 * @param status  状态码（见 app_comm.h 的 COMM_ST_*）
 * @param cmd_id  回显的命令 ID
 */
void Bsp_Comm_SendResp(uint8_t status, uint8_t cmd_id);

/** 发任意原始字节（给 `comm send` 调试用）。 */
void Bsp_Comm_SendRaw(const uint8_t *buf, uint16_t len);

/** 发一个完整的 6 字节指令帧（HEAD + payload4 + TAIL）。 */
void Bsp_Comm_SendFrame(const uint8_t *payload4);

/* ---- 调试注入 ---- */

/**
 * @brief 直接往解析状态机注入一个字节（不走串口）。
 *
 * `comm test` 用它来做端到端自测：不需要香橙派，也能验证
 * 「帧解析 -> 命令表 -> 动作分发 -> 回应」整条链路。
 */
void Bsp_Comm_InjectByte(uint8_t b);

/* ---- 统计 ---- */

uint32_t Bsp_Comm_FrameOk(void);      /* 累计合法帧 */
uint32_t Bsp_Comm_FrameBad(void);     /* 帧尾错（校验失败）*/
uint32_t Bsp_Comm_BytesFed(void);     /* 累计喂进解析器的字节 */
uint32_t Bsp_Comm_QueueDrop(void);    /* 队列满丢弃的帧 */
uint32_t Bsp_Comm_RespSent(void);     /* 累计发出的回应帧 */
uint32_t Bsp_Comm_TxBytes(void);      /* 累计发出的字节 */

/** 打印配置与统计（给 `comm` 命令用）。 */
void Bsp_Comm_Dump(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_COMM_H */
