#include "can_port.h"
#include "motor_control.h"
#include "arm_system.h"

CAN_HandleTypeDef hcan1;

void MX_CAN1_Init(void)
{
    /* APB1=42 MHz，Prescaler=3、14 TQ/bit，对应 1 Mbps CAN。 */
    hcan1.Instance = CAN1;
    hcan1.Init.Prescaler = 3;
    hcan1.Init.Mode = CAN_MODE_NORMAL;
    hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
    hcan1.Init.TimeSeg1 = CAN_BS1_9TQ;
    hcan1.Init.TimeSeg2 = CAN_BS2_4TQ;
    hcan1.Init.TimeTriggeredMode = DISABLE;
    hcan1.Init.AutoBusOff = ENABLE;
    hcan1.Init.AutoWakeUp = DISABLE;
    hcan1.Init.AutoRetransmission = ENABLE;
    hcan1.Init.ReceiveFifoLocked = DISABLE;
    hcan1.Init.TransmitFifoPriority = ENABLE;
    if (HAL_CAN_Init(&hcan1) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_CAN_MspInit(CAN_HandleTypeDef *can_handle)
{
    if (can_handle->Instance != CAN1) {
        return;
    }

    /* RoboMaster C 板 CAN1 使用 PD0/RX、PD1/TX，复用功能为 AF9。 */
    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOD, &gpio);

    HAL_NVIC_SetPriority(CAN1_TX_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
}

bool CAN_PortStart(void)
{
    /*
     * 32 位掩码过滤器：放行 0x200~0x207（电调 ID1~ID8 的反馈帧），
     * 即忽略标准帧 ID 的低 3 位、高 8 位固定为 0x200。
     * 当前用到 0x201(大臂) 和 0x202(小臂)，其他 ID 由 Motor_OnCanFeedback 忽略。
     */
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = (uint16_t)(0x200U << 5);
    filter.FilterIdLow = 0;
    filter.FilterMaskIdHigh = (uint16_t)(0x7F8U << 5);
    filter.FilterMaskIdLow = 0;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;

    return HAL_CAN_ConfigFilter(&hcan1, &filter) == HAL_OK &&
           HAL_CAN_Start(&hcan1) == HAL_OK &&
           HAL_CAN_ActivateNotification(&hcan1,
               CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_BUSOFF | CAN_IT_ERROR) == HAL_OK;
}

bool CAN_SendMotorCurrent(int16_t arm_current, int16_t forearm_current)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};
    uint32_t mailbox;

    header.StdId = MOTOR_COMMAND_ID;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8;
    header.TransmitGlobalTime = DISABLE;
    /* 大疆协议使用大端序：DATA[0..1]=电调ID1(大臂)，DATA[2..3]=电调ID2(小臂) */
    data[0] = (uint8_t)((uint16_t)arm_current >> 8);
    data[1] = (uint8_t)arm_current;
    data[2] = (uint8_t)((uint16_t)forearm_current >> 8);
    data[3] = (uint8_t)forearm_current;

    /* 邮箱暂满不判为总线故障，下一控制周期会再次发送最新命令。 */
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U) {
        motor[MOTOR_INDEX_ARM].tx_busy_count++;
        motor[MOTOR_INDEX_FOREARM].tx_busy_count++;
        return true;
    }

    return HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox) == HAL_OK;
}

void CAN_AbortPendingMotorCommands(void)
{
    (void)HAL_CAN_AbortTxRequest(&hcan1,
        CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can_handle)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    /* 一次中断排空 FIFO，避免高反馈频率下遗留旧帧。 */
    while (HAL_CAN_GetRxFifoFillLevel(can_handle, CAN_RX_FIFO0) > 0U) {
        if (HAL_CAN_GetRxMessage(can_handle, CAN_RX_FIFO0, &header, data) != HAL_OK) {
            ArmSystem_FaultStop(4U);
            return;
        }
        if (header.IDE == CAN_ID_STD && header.RTR == CAN_RTR_DATA && header.DLC == 8U) {
            Motor_OnCanFeedback(header.StdId, data);
        }
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *can_handle)
{
    /* 首帧反馈前允许 ABOM 恢复；链路建立后的错误才锁存整臂故障。 */
    const bool established = Motor_AnyLinkEstablished();
    Motor_OnCanError(HAL_CAN_GetError(can_handle));
    if (established) {
        ArmSystem_FaultStop(5U);
    }
}
