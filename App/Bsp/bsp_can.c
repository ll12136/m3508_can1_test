/**
 * @file    bsp_can.c
 * @brief   板级驱动：CAN 收发（中断接收 + 事件发送）。
 *
 * 移植自 D:\RM\RC\User\drv_can.c，精简到单总线（CAN1）。
 *
 * 硬件：
 *   引脚：PD0 = CAN1_RX，PD1 = CAN1_TX（AF9，无需重映射）
 *   速率：1 Mbps（APB1 42MHz / Prescaler 3 / BS1 10TQ / BS2 3TQ）
 *
 * ⚠️ C 板每路 CAN **已自带 120Ω 终端电阻**（R91，0402 焊接）。
 *    只接 C 板一端的短线时不要再外加终端电阻，否则并联成 ~60Ω 过载。
 */

#include "bsp_can.h"

#include "can.h"    /* CubeMX 生成的 hcan1 */

/* 滤波器组号：F407 的 CAN1/CAN2 共享 28 组滤波器，0~13 归 CAN1。 */
#define BSP_CAN_FILTER_BANK 0U

/* 接收回调 */
static BSP_CAN_Call_Back s_callback = NULL;

/* ---- 发送统计 ---- */
static uint32_t s_tx_submitted  = 0U;   /* 成功提交进邮箱的帧数 */
static uint32_t s_tx_fail       = 0U;   /* 邮箱满，提交失败的帧数 */
static uint32_t s_tx_fail_run   = 0U;
static uint32_t s_tx_fail_max   = 0U;
static uint32_t s_tx_completed  = 0U;   /* 确认发送成功（TXOK）的帧数 */
static uint32_t s_tx_lost       = 0U;   /* 完成但未成功（TERR/ALST）的帧数 */
static uint32_t s_tx_pending    = 0U;   /* 已提交但还没确认结果的邮箱位图 */

void Bsp_Can_Init(BSP_CAN_Call_Back callback)
{
    s_callback = callback;

    s_tx_submitted = 0U;
    s_tx_fail      = 0U;
    s_tx_fail_run  = 0U;
    s_tx_fail_max  = 0U;
    s_tx_completed = 0U;
    s_tx_lost      = 0U;
    s_tx_pending   = 0U;

    (void)HAL_CAN_Start(&hcan1);
    __HAL_CAN_ENABLE_IT(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    /* mask=0 表示不过滤 ID，全部进 FIFO0，在回调里按 ID 分发。
     * 上层只接几个 ID，但先全收便于调试（能看见总线上的一切）。 */
    Bsp_Can_FilterConfig(&hcan1, BSP_CAN_FILTER_BANK, CAN_FILTER_FIFO0, 0U, 0U);
}

void Bsp_Can_FilterConfig(CAN_HandleTypeDef *hcan, uint8_t bank,
                          uint32_t fifo, uint32_t id, uint32_t mask)
{
    CAN_FilterTypeDef filter = {0};

    filter.FilterActivation     = ENABLE;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterBank           = bank & 0x1FU;
    filter.FilterFIFOAssignment = fifo;
    filter.FilterIdHigh         = (uint16_t)((id & 0x7FFU) << 5);
    filter.FilterIdLow          = 0x0000;
    filter.FilterMaskIdHigh     = (uint16_t)((mask & 0x7FFU) << 5);
    filter.FilterMaskIdLow      = 0x0000;
    /* 本工程不用 CAN2，但 HAL 每次都会用这个值重写 FMR.CAN2SB，
     * 保持 CubeMX 默认的 14 以免以后加 CAN2 时踩坑。 */
    filter.SlaveStartFilterBank = 14U;

    (void)HAL_CAN_ConfigFilter(hcan, &filter);
}

uint8_t Bsp_Can_Send(CAN_HandleTypeDef *hcan, uint16_t id,
                     const uint8_t *data, uint16_t length)
{
    CAN_TxHeaderTypeDef tx_header = {0};
    uint32_t used_mailbox = 0U;

    /* ⚠ 长度必须**恰好** 8：HAL 的 HAL_CAN_AddTxMessage 会无条件读取
     *   aData[0..7]（写 TDHR/TDLR），只挡 `> 8` 会让短缓冲被越界读。 */
    if ((hcan == NULL) || (data == NULL) || (length != BSP_CAN_FRAME_LEN) ||
        (id > 0x7FFU))
    {
        return 0xFFU;
    }

    tx_header.StdId = id;
    tx_header.ExtId = 0U;
    tx_header.IDE   = CAN_ID_STD;
    tx_header.RTR   = CAN_RTR_DATA;
    tx_header.DLC   = (uint32_t)length;

    uint8_t rc = (uint8_t)HAL_CAN_AddTxMessage(hcan, &tx_header, (uint8_t *)data,
                                              &used_mailbox);

    if (rc == (uint8_t)HAL_OK)
    {
        s_tx_submitted++;
        s_tx_pending |= used_mailbox;   /* used_mailbox 已是位掩码，直接并进去 */
        s_tx_fail_run = 0U;
    }
    else
    {
        s_tx_fail++;
        if (s_tx_fail_run < 0xFFFFFFU)
        {
            s_tx_fail_run++;
        }
        if (s_tx_fail_run > s_tx_fail_max)
        {
            s_tx_fail_max = s_tx_fail_run;
        }
    }

    return rc;
}

/**
 * @brief 轮询发送邮箱的完成标志（由 1kHz 控制周期调用）。
 *
 * 为什么必须做：
 *   HAL_CAN_AddTxMessage 返回 HAL_OK 只表示"提交进了邮箱"，
 *   不表示真的发出去了。邮箱只有 3 个，只提交不回收很快会满。
 *
 * 寄存器说明（STM32F4 bxCAN，CAN_TSR）：
 *   每个邮箱占 8 位：mailbox0 -> bit0~7，mailbox1 -> bit8~15，mailbox2 -> bit16~23
 *   组内偏移：+0 = RQCPx（请求完成），+1 = TXOKx（发送成功），
 *            +2 = ALSTx（仲裁丢失），+3 = TERRx（发送错误）
 *   所以三个邮箱的 RQCP 是 bit0/8/16，TXOK 是 bit1/9/17。
 *
 * ⚠️ RQCP 是 **write-1-to-clear**：不清掉的话下一帧的结果会读到旧值。
 */
void Bsp_Can_PollTx(void)
{
    for (uint32_t i = 0U; i < 3U; i++)
    {
        uint32_t shift    = 8U * i;
        uint32_t rqcp_bit = (uint32_t)(CAN_TSR_RQCP0 << shift);
        uint32_t txok_bit = (uint32_t)(CAN_TSR_TXOK0 << shift);
        uint32_t mailbox  = 1UL << i;

        /* 只处理"提交过"的邮箱 */
        if ((s_tx_pending & mailbox) == 0U)
        {
            continue;
        }

        /* ⚠️ 每轮重新读 TSR，不要用函数开头的快照：
         *    上一次循环里的 write-1-to-clear 会改变它。 */
        uint32_t tsr = hcan1.Instance->TSR;

        if ((tsr & rqcp_bit) == 0U)
        {
            continue;   /* 还没发完 */
        }

        if ((tsr & txok_bit) != 0U)
        {
            s_tx_completed++;
        }
        else
        {
            /* 完成了但没成功：仲裁丢失 / 发送错误 / 无人应答 */
            s_tx_lost++;
        }

        s_tx_pending &= ~mailbox;
        hcan1.Instance->TSR = rqcp_bit;   /* write-1-to-clear */
    }
}

uint32_t Bsp_Can_GetErrorState(void)      { return hcan1.Instance->ESR; }
uint32_t Bsp_Can_GetTxStatus(void)        { return hcan1.Instance->TSR; }
uint32_t Bsp_Can_GetTxPendingMask(void)   { return s_tx_pending; }
uint32_t Bsp_Can_GetTxSubmitted(void)     { return s_tx_submitted;  }
uint32_t Bsp_Can_GetTxCompleted(void)     { return s_tx_completed;  }
uint32_t Bsp_Can_GetTxLost(void)          { return s_tx_lost;       }
uint32_t Bsp_Can_GetTxFailCount(void)     { return s_tx_fail;       }
uint32_t Bsp_Can_GetTxFailRun(void)       { return s_tx_fail_run;   }
uint32_t Bsp_Can_GetTxFailRunMax(void)    { return s_tx_fail_max;   }

/**
 * @brief CAN RX FIFO0 中断回调（HAL 弱函数，这里强定义覆盖）。
 *
 * ⚠️ 中断上下文：只做"取帧 + 分发"，回调里绝不许阻塞
 *    （printf / 互斥量 / FreeRTOS 阻塞调用都不行）。
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    static Struct_CAN_Rx_Buffer rx_buf;

    if ((hcan == NULL) || (hcan->Instance != CAN1))
    {
        return;
    }

    /* 一次取空 FIFO0（最多 BSP_CAN_RX_DRAIN_MAX 帧），
     * 避免连续突发时反复进出中断。 */
    for (uint8_t i = 0U; i < BSP_CAN_RX_DRAIN_MAX; i++)
    {
        if (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) == 0U)
        {
            break;
        }

        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0,
                                 &rx_buf.Header, rx_buf.Data) != HAL_OK)
        {
            break;
        }

        if (s_callback != NULL)
        {
            s_callback(&rx_buf);
        }
    }
}
