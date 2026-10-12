/**
 * @file    bsp_comm.c
 * @brief   板级驱动：香橙派指令帧收发（USART6）。
 *
 * 只做字节流 <-> 帧，不含业务语义。协议定义见 bsp_comm.h。
 */

#include "bsp_comm.h"

#include "bsp_serial.h"         /* USART6 收发 API */
#include "cmsis_os.h"
#include "app_console.h"        /* App_Console_FmtF：不用 %f */

#include <stddef.h>             /* NULL */
#include <string.h>

/* ==================================================================
 * 帧解析状态机
 * ------------------------------------------------------------------
 * 逐字节推进，只按**位置**判断，不做任何转义处理：
 *
 *   等 HEAD  -> 收 4 字节载荷 -> 等 TAIL
 *               帧尾对 -> 入队
 *               帧尾错 -> FrameBad++，回到"等 HEAD"重新同步
 *
 * 为什么不用转义：帧长固定 6 字节，载荷里出现 HEAD/TAIL 也不影响 ——
 * 状态机只看第 0 和第 5 个字节的位置，中间的不做特殊处理。
 * ================================================================== */
typedef enum
{
    RX_WAIT_HEAD = 0,
    RX_PAYLOAD,
    RX_WAIT_TAIL
} Enum_RxState;

static Enum_RxState s_state   = RX_WAIT_HEAD;
static uint8_t      s_payload[COMM_PAYLOAD_LEN];
static uint8_t      s_pl_idx  = 0U;

/* ---- 帧队列（任务上下文读写，不需要临界区）---- */
static uint8_t  s_q_buf[COMM_RX_QUEUE_LEN][COMM_PAYLOAD_LEN];
static volatile uint8_t s_q_head = 0U;
static volatile uint8_t s_q_tail = 0U;

/* ---- 统计 ---- */
static volatile uint32_t s_frame_ok   = 0U;
static volatile uint32_t s_frame_bad  = 0U;
static volatile uint32_t s_bytes_fed  = 0U;
static volatile uint32_t s_queue_drop = 0U;
static volatile uint32_t s_resp_sent  = 0U;
static volatile uint32_t s_tx_bytes   = 0U;

/* 帧内字节超时跟踪。
 * last_tick 每次收到字节时刷新；Bsp_Comm_Poll 里比较当前 tick，
 * 超过 COMM_INTERBYTE_TIMEOUT_MS 就复位状态机。 */
static uint32_t s_last_byte_tick = 0U;
static uint8_t  s_got_any_byte   = 0U;

/* 每轮 Bsp_Comm_Poll 最多处理的字节数。
 * 5ms 一轮、115200 波特率 -> 每轮最多约 57 字节。
 * 取 96 留余量，同时防止某次突发把任务卡太久。 */
#define COMM_POLL_MAX_BYTES 96U

/* 帧内字节超时（ms）与轮询周期（ms）。
 * 超时取 20ms：115200 下 6 字节只需 0.52ms，20ms 是很宽松的上限，
 * 正常连续帧绝不会触发。 */
#define COMM_INTERBYTE_TIMEOUT_MS  20U
#define COMM_POLL_PERIOD_MS         5U

/**
 * 复位解析状态机（不碰队列和统计）。
 *
 * 用途：帧内字节间隔超时 -> 认定这一帧废了，回到"等帧头"。
 * 这样半帧不会长期霸占状态机、把后续帧吃掉。
 */
static void parser_reset(void)
{
    s_state  = RX_WAIT_HEAD;
    s_pl_idx = 0U;
}

/* ==================================================================
 * 初始化
 * ================================================================== */
void Bsp_Comm_Init(void)
{
    s_state  = RX_WAIT_HEAD;
    s_pl_idx = 0U;
    s_q_head = 0U;
    s_q_tail = 0U;

    s_frame_ok   = 0U;
    s_frame_bad  = 0U;
    s_bytes_fed  = 0U;
    s_queue_drop = 0U;
    s_resp_sent  = 0U;
    s_tx_bytes   = 0U;

    s_last_byte_tick = 0U;
    s_got_any_byte   = 0U;
}

void Bsp_Comm_StartRx(void)
{
    Bsp_Serial6_StartRx();
}

/* ==================================================================
 * 解析
 * ================================================================== */

/** 把一帧载荷入队。队列满就丢**最新**帧（保旧帧，旧帧可能正在执行）。 */
static void frame_enqueue(const uint8_t *payload)
{
    uint8_t next = (uint8_t)((s_q_head + 1U) % COMM_RX_QUEUE_LEN);

    if (next == s_q_tail)
    {
        s_queue_drop++;
        return;
    }

    for (uint8_t i = 0U; i < COMM_PAYLOAD_LEN; i++)
    {
        s_q_buf[s_q_head][i] = payload[i];
    }
    s_q_head = next;

    s_frame_ok++;
}

/**
 * @brief 喂一个字节给解析状态机。
 *
 * 注意：帧尾错的时候**不回退已收的载荷**，直接回到"等 HEAD"。
 * 这样即使中间丢字节，也能在下一帧的 HEAD 处重新同步。
 */
void Bsp_Comm_InjectByte(uint8_t b)
{
    s_bytes_fed++;

    /* 刷新帧内字节计时（超时判定用） */
    s_last_byte_tick = (uint32_t)osKernelGetTickCount();
    s_got_any_byte   = 1U;

    switch (s_state)
    {
        case RX_WAIT_HEAD:
            if (b == COMM_FRAME_HEAD)
            {
                s_pl_idx = 0U;
                s_state  = RX_PAYLOAD;
            }
            /* 不是帧头就继续等（自然丢弃噪声）*/
            break;

        case RX_PAYLOAD:
            s_payload[s_pl_idx] = b;
            s_pl_idx++;
            if (s_pl_idx >= COMM_PAYLOAD_LEN)
            {
                s_state = RX_WAIT_TAIL;
            }
            break;

        case RX_WAIT_TAIL:
            if (b == COMM_FRAME_TAIL)
            {
                frame_enqueue(s_payload);
            }
            else
            {
                s_frame_bad++;
            }
            /* 无论对错都回到等帧头，重新同步 */
            s_state  = RX_WAIT_HEAD;
            s_pl_idx = 0U;
            break;

        default:
            s_state = RX_WAIT_HEAD;
            break;
    }
}

uint8_t Bsp_Comm_Poll(void)
{
    uint16_t processed = 0U;
    uint8_t  byte;

    /* ---- 帧内字节超时检查 ----
     * 收到过半帧、但距上一个字节已超过超时门限 -> 复位状态机。
     * 防止半帧长期卡住解析器、把后续帧的字节吃掉。 */
    if ((s_state != RX_WAIT_HEAD) && (s_got_any_byte != 0U))
    {
        uint32_t now   = (uint32_t)osKernelGetTickCount();
        uint32_t delta = now - s_last_byte_tick;
        if (delta > COMM_INTERBYTE_TIMEOUT_MS)
        {
            parser_reset();
        }
    }

    while (processed < COMM_POLL_MAX_BYTES)
    {
        if (Bsp_Serial6_RxPop(&byte) == 0)
        {
            break;   /* 缓冲空 */
        }
        Bsp_Comm_InjectByte(byte);
        processed++;
    }

    /* 返回本轮新增的合法帧数：用静态变量记"上次报过的总数"求差。 */
    static uint32_t s_last_reported = 0U;
    uint32_t now   = s_frame_ok;
    uint8_t  delta = (uint8_t)(now - s_last_reported);
    s_last_reported = now;
    return delta;
}

int Bsp_Comm_RxPop(uint8_t *payload4, uint8_t *cmd_id)
{
    if (s_q_tail == s_q_head)
    {
        return 0;   /* 空 */
    }

    if (payload4 != NULL)
    {
        for (uint8_t i = 0U; i < COMM_PAYLOAD_LEN; i++)
        {
            payload4[i] = s_q_buf[s_q_tail][i];
        }
    }
    if (cmd_id != NULL)
    {
        *cmd_id = s_q_buf[s_q_tail][0];
    }

    s_q_tail = (uint8_t)((s_q_tail + 1U) % COMM_RX_QUEUE_LEN);
    return 1;
}

/* ==================================================================
 * 发送
 * ================================================================== */
void Bsp_Comm_SendRaw(const uint8_t *buf, uint16_t len)
{
    if ((buf == NULL) || (len == 0U))
    {
        return;
    }
    Bsp_Serial6_Write(buf, len);
    s_tx_bytes += len;
}

void Bsp_Comm_SendResp(uint8_t status, uint8_t cmd_id)
{
    uint8_t frame[COMM_RESP_LEN];

    frame[0] = COMM_FRAME_HEAD;
    frame[1] = status;
    frame[2] = cmd_id;
    frame[3] = COMM_FRAME_TAIL;

    Bsp_Comm_SendRaw(frame, COMM_RESP_LEN);
    s_resp_sent++;
}

void Bsp_Comm_SendFrame(const uint8_t *payload4)
{
    uint8_t frame[COMM_FRAME_LEN];

    if (payload4 == NULL)
    {
        return;
    }

    frame[0] = COMM_FRAME_HEAD;
    for (uint8_t i = 0U; i < COMM_PAYLOAD_LEN; i++)
    {
        frame[1U + i] = payload4[i];
    }
    frame[COMM_FRAME_LEN - 1U] = COMM_FRAME_TAIL;

    Bsp_Comm_SendRaw(frame, COMM_FRAME_LEN);
}

/* ==================================================================
 * 统计 / 打印
 * ================================================================== */
uint32_t Bsp_Comm_FrameOk(void)    { return s_frame_ok; }
uint32_t Bsp_Comm_FrameBad(void)   { return s_frame_bad; }
uint32_t Bsp_Comm_BytesFed(void)   { return s_bytes_fed; }
uint32_t Bsp_Comm_QueueDrop(void)  { return s_queue_drop; }
uint32_t Bsp_Comm_RespSent(void)   { return s_resp_sent; }
uint32_t Bsp_Comm_TxBytes(void)    { return s_tx_bytes; }

void Bsp_Comm_Dump(void)
{
    Bsp_Serial_Printf("--- 香橙派通信 (%s) ---\r\n", Bsp_Serial6_PortName());
    Bsp_Serial_Printf("  帧格式: HEAD(0x%02X) + CMD + ARG[3] + TAIL(0x%02X) = %u 字节\r\n",
                      (unsigned)COMM_FRAME_HEAD, (unsigned)COMM_FRAME_TAIL,
                      (unsigned)COMM_FRAME_LEN);
    Bsp_Serial_Printf("  回应帧: HEAD + STATUS + CMD + TAIL = %u 字节\r\n",
                      (unsigned)COMM_RESP_LEN);
    Bsp_Serial_Printf("  RX: 字节=%lu  合法帧=%lu  校验失败=%lu  队列丢弃=%lu\r\n",
                      (unsigned long)s_bytes_fed,
                      (unsigned long)s_frame_ok,
                      (unsigned long)s_frame_bad,
                      (unsigned long)s_queue_drop);
    Bsp_Serial_Printf("  TX: 回应帧=%lu  字节=%lu\r\n",
                      (unsigned long)s_resp_sent,
                      (unsigned long)s_tx_bytes);
    Bsp_Serial_Printf("  USART6 硬件收字节=%lu  缓冲丢弃=%lu\r\n",
                      (unsigned long)Bsp_Serial6_RxTotal(),
                      (unsigned long)Bsp_Serial6_RxDropped());
}
