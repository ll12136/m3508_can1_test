/**
 * @file    dvc_m3508.c
 * @brief   器件驱动：DJI M3508 + C620（CAN 控制）。
 *
 * 移植自 D:\RM\RC\User\dvc_motor.c，精简为两个电机、只支持 C620。
 */

#include "dvc_m3508.h"

#include "bsp_can.h"
#include "can.h"
#include "bsp_serial.h"
#include "app_console.h"   /* App_Console_FmtF：不用 %f 的定点打印 */   /* DumpAdaptTable 要打印 */       /* CubeMX 生成的 hcan1 */

#include <math.h>
#include <string.h>   /* memset */

/* 临界区宏（taskENTER_CRITICAL / taskEXIT_CRITICAL）在这里 */
#include "FreeRTOS.h"
#include "task.h"

/* ==================================================================
 * 0x200 电流指令帧
 * ------------------------------------------------------------------
 * 8 字节 = 4 个 **大端 int16**，依次对应电机 ID 1~4。
 * 本工程用 ID 1、2 → 字节 0~1 和 2~3；高 4 字节保持 0。
 *
 * ⚠️ 这帧由 Dvc_M3508_ControlLoop() 每 1ms 发一次，**不能停**：
 *    C620 约 100ms 收不到指令就停机保护。
 * ================================================================== */
#define DVC_M3508_CMD_CAN_ID   0x200U
#define DVC_M3508_FB_CAN_ID_MIN 0x201U
#define DVC_M3508_FB_CAN_ID_MAX 0x204U

static uint8_t s_cmd_frame[BSP_CAN_FRAME_LEN];

/* ==================================================================
 * 电机对象
 * ================================================================== */
#define MOTOR_COUNT 2U

static Struct_Dvc_M3508 s_motors[MOTOR_COUNT];

/* ISR 用的 ID -> 对象映射，避免在中断里遍历 */
static Struct_Dvc_M3508 *s_id_map[5] = { NULL, NULL, NULL, NULL, NULL };

/* 初始化是否已完成 */
static uint8_t s_inited = 0U;

/* ==================================================================
 * 内部工具
 * ================================================================== */

/** 把浮点输出钳位到 [-16384, 16384] 后按大端 int16 写入帧的指定偏移。 */
static void motor_output(Struct_Dvc_M3508 *motor)
{
    if (motor == NULL)
    {
        return;
    }

    float out = motor->Out;

    /* 最后一道防线：任何上游产生的 NaN / inf 都不许上总线。
     * 钳位比较对 NaN 全为 false，(int16_t)NaN 是实现定义行为，
     * 垃圾值会直接写进电流帧 —— 那会真的让电机猛冲。 */
    if (!isfinite(out))
    {
        out = 0.0f;
    }
    if (out > (float)DVC_M3508_OUTPUT_MAX)
    {
        out = (float)DVC_M3508_OUTPUT_MAX;
    }
    else if (out < -(float)DVC_M3508_OUTPUT_MAX)
    {
        out = -(float)DVC_M3508_OUTPUT_MAX;
    }

    /* 方向符号：把物理方向约定映射回硬件方向。
     * Dir_Sign = -1 时，正的目标电流实际给负的硬件电流。 */
    out = out * (float)motor->Dir_Sign;

    int16_t out_i16 = (int16_t)out;

    /* ID 1 -> 偏移 0，ID 2 -> 偏移 2，以此类推 */
    uint8_t offset = (uint8_t)((motor->Id - DVC_M3508_ID_1) * 2U);
    s_cmd_frame[offset]      = (uint8_t)((out_i16 >> 8) & 0xFF);
    s_cmd_frame[offset + 1U] = (uint8_t)(out_i16 & 0xFF);
}

/** 把角度映射到补偿表的格子号。
 *  角度可能超出 ±π（软限位内），所以先把弧度折到 [-π, π] 再分格。 */
static uint8_t adapt_bucket(float ang_rad)
{
    const float pi = 3.14159265f;
    float a = ang_rad;

    /* 折到 [-pi, pi] */
    while (a >  pi) { a -= 2.0f * pi; }
    while (a < -pi) { a += 2.0f * pi; }

    /* [-pi, pi] -> [0, 2pi) -> [0, BUCKETS) */
    float t = (a + pi) / (2.0f * pi);          /* 0.0 ~ 1.0 */
    int32_t idx = (int32_t)(t * (float)DVC_M3508_ADAPT_BUCKETS);
    if (idx < 0) { idx = 0; }
    if (idx >= (int32_t)DVC_M3508_ADAPT_BUCKETS)
    {
        idx = (int32_t)DVC_M3508_ADAPT_BUCKETS - 1;
    }
    return (uint8_t)idx;
}

/** 读当前格子的补偿值。 */
static float adapt_get(const Struct_Dvc_M3508 *motor, int8_t dir)
{
    uint8_t b = adapt_bucket(motor->Now_Angle);
    return (dir > 0) ? motor->Break_Tbl_Up[b] : motor->Break_Tbl_Down[b];
}

/** 写当前格子的补偿值。 */
static void adapt_set(Struct_Dvc_M3508 *motor, int8_t dir, float v)
{
    uint8_t b = adapt_bucket(motor->Now_Angle);
    if (dir > 0) { motor->Break_Tbl_Up[b]   = v; }
    else         { motor->Break_Tbl_Down[b] = v; }
}

/** 复位 PID 内部状态。 */
static void pid_reset(Class_PID *pid, float now)
{
    pid->Pre_Now        = now;
    pid->Pre_Target     = 0.0f;
    pid->Pre_Out        = 0.0f;
    pid->Pre_Error      = 0.0f;
    pid->Out            = 0.0f;
    pid->Target         = 0.0f;
    pid->Now            = now;
    pid->Integral_Error = 0.0f;
    pid->I_Aw_Out       = 0.0f;
}

/** 从 ISR 拷贝一组一致的原始反馈（短暂进临界区）。 */
static void snapshot_feedback(Struct_Dvc_M3508 *motor,
                              uint16_t *enc, int16_t *omega, int16_t *torque)
{
    taskENTER_CRITICAL();
    *enc    = motor->Rx_Encoder;
    *omega  = motor->Rx_Omega;
    *torque = motor->Rx_Torque;
    taskEXIT_CRITICAL();
}

/** 任务上下文：原始反馈 -> 多圈累计 + 物理量。 */
static void update_feedback(Struct_Dvc_M3508 *motor)
{
    uint16_t rx_encoder;
    int16_t  rx_omega;
    int16_t  rx_torque;

    snapshot_feedback(motor, &rx_encoder, &rx_omega, &rx_torque);

    int16_t delta = (int16_t)(rx_encoder - motor->Pre_Encoder);
    motor->Pre_Encoder = rx_encoder;

    /* 跨圈判定：单次跳变超过半圈就认为过零。
     * ⚠️ 阈值 4096 假设 1ms 内不会真的转过半圈 —— 对机械臂关节成立。
     *    如果以后要高速运行，这个假设要重新检查。 */
    if (delta < -4096)
    {
        motor->Total_Round++;
    }
    else if (delta > 4096)
    {
        motor->Total_Round--;
    }

    motor->Total_Encoder = motor->Total_Round * DVC_M3508_ENCODER_PER_ROUND
                         + (int32_t)rx_encoder;

    /* 位置 = 相对**零点参考**的转子计数。
     *
     * 没有限位开关时，"零点"就是上电位置（Zero_Encoder 初值 0），
     * 所以上电那一刻 Now_Angle 正好是 0。
     * 敲 `zero` 命令会把当前计数记为新零点（重新对准机械零位）。
     *
     * ⚠️ 关键限制：M3508 编码器是**单圈增量**，输出轴转过一整圈后会绕回。
     *    所以这个角度只在**一圈以内**无歧义 —— 机械臂关节行程远小于一圈，
     *    够用；但不要指望它像绝对编码器那样任意多圈都准。 */
    motor->Relative_Encoder = motor->Total_Encoder - motor->Zero_Encoder;

    /* 转子圈数 -> 关节角（rad）：除以减速比，再乘方向符号。
     * ⚠️ 方向符号必须和 motor_output() 里的一致，
     *    否则「正电流」和「角度增大」对不上，PID 会变成正反馈。 */
    /* ⚠️ 分母用 **Gear_Ratio（总减速比）**，不是内置的 19.2032。
     *    外部减速器在编码器-关节之间，必须一起除。 */
    motor->Now_Angle = (float)motor->Relative_Encoder
                     / (float)DVC_M3508_ENCODER_PER_ROUND
                     * 2.0f * 3.14159265f
                     / motor->Gear_Ratio
                     * (float)motor->Dir_Sign;

    motor->Now_Omega       = (float)rx_omega * DVC_M3508_RPM_TO_RADPS
                           / motor->Gear_Ratio
                           * (float)motor->Dir_Sign;
    motor->Now_Torque      = (float)rx_torque;
    motor->Now_Temperature = (uint8_t)motor->Rx_Temperature;
}

/** 在线判定：多久没收到反馈了。 */
static void update_online(Struct_Dvc_M3508 *motor)
{
    uint32_t tick;
    uint8_t  seen;

    taskENTER_CRITICAL();
    tick = motor->Rx_Tick;
    seen = motor->Rx_Seen;
    taskEXIT_CRITICAL();

    motor->Offline_Ms = HAL_GetTick() - tick;

    motor->Status = (seen && (motor->Offline_Ms < DVC_M3508_OFFLINE_MS))
                  ? DVC_M3508_STATUS_ENABLE
                  : DVC_M3508_STATUS_DISABLE;
}

/** 跑一遍控制环，算出 motor->Out。 */
static void run_control(Struct_Dvc_M3508 *motor)
{
    /* 离线电机不得因旧目标或旧 PID 状态重新产生非零电流。 */
    if (motor->Status != DVC_M3508_STATUS_ENABLE)
    {
        Dvc_M3508_ForceStop(motor);
        return;
    }

    /* --------------------------------------------------------------
     * 软限位：**最高优先级**，在 PID 之前判断。
     *
     * 为什么必须在 PID 之前：
     *   如果让 PID 先算出电流、再限位，那这一次循环里 PID 的
     *   积分项已经累积了 —— 越界时积分会越积越大（windup），
     *   等回到范围内会猛地冲出去。所以先检查、直接返回。
     * -------------------------------------------------------------- */
    if ((motor->Now_Angle < motor->Limit_Min) ||
        (motor->Now_Angle > motor->Limit_Max))
    {
        if (!motor->Limit_Hit)
        {
            motor->Limit_Hit = 1U;   /* 只在刚越界那一次动作（清 PID） */
            Dvc_M3508_ForceStop(motor);
        }
        motor->Out = 0.0f;           /* 每拍都确认输出为 0 */
        return;
    }

    /* 越界后回到范围内：清一次 PID 状态，避免带着越界期间的残留积分 */
    if (motor->Limit_Hit)
    {
        motor->Limit_Hit = 0U;
        pid_reset(&motor->PID_Angle, motor->Now_Angle);
        pid_reset(&motor->PID_Omega, motor->Now_Omega);
    }

    switch (motor->Mode)
    {
        case DVC_M3508_MODE_OPENLOOP:
            /* Out 由外部直接设定，不覆盖 */
            break;


        case DVC_M3508_MODE_OMEGA:
            PID_Set_Target(&motor->PID_Omega, motor->Target_Omega);
            PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
            PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);
            motor->Out = PID_Get_Out(&motor->PID_Omega);
            break;

        case DVC_M3508_MODE_ANGLE:
        {
            /* ==========================================================
             * 死区冻结 —— 到位后完全停手
             * ----------------------------------------------------------
             * 必须在跑 PID **之前**判断。否则进死区后 PID 仍在积分，
             * 累积到能推动时冲出去 -> 误差反向 -> 再累积 -> **持续抖动**。
             *
             * 冻结时输出 0：本机构静摩擦极大，不给电也能自锁，
             * 所以 0 电流不会让关节滑走。
             * ========================================================== */
            if (motor->Pos_Enabled != 0U)
            {
                float e = motor->Target_Pos - motor->Now_Angle;
                float rel = motor->Pos_Release_Band;

                if (motor->Pos_Frozen != 0U)
                {
                    /* 已冻结：只在**被外力推开**时才解冻。
                     * 门限用 Release_Band（比死区大），留迟滞。 */
                    float th = (rel > 0.0f) ? rel : motor->Pos_Deadband;

                    if ((e <= th) && (e >= -th))
                    {
                        /* 保持冻结：输出**保持电流**（不是 0）。
                         * 小臂 Hold_Current > 0，因为它的静摩擦撑不住重力；
                         * 大臂 Hold_Current = 0，它自己能锁住。 */
                        motor->Out = motor->Hold_Current;
                        break;
                    }

                    /* 超出解冻门限 -> 解冻接管 */
                    motor->Pos_Frozen = 0U;
                    pid_reset(&motor->PID_Angle, motor->Now_Angle);
                    pid_reset(&motor->PID_Omega, motor->Now_Omega);
                }
            }

            /* 角度环 -> 速度环 -> 电流，两级级联 */
            PID_Set_Target(&motor->PID_Angle, motor->Target_Angle);
            PID_Set_Now(&motor->PID_Angle, motor->Now_Angle);
            PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Angle);

            motor->Target_Omega = PID_Get_Out(&motor->PID_Angle);

            PID_Set_Target(&motor->PID_Omega, motor->Target_Omega);
            PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
            PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);

            float pid_out = PID_Get_Out(&motor->PID_Omega);

            /* ----------------------------------------------------------
             * 摩擦补偿（针对粘滞系统）
             * ----------------------------------------------------------
             * 实测：输出 < ~780 时关节纹丝不动（静摩擦极大，机械自锁）。
             * 所以纯 PID 有两个毛病：
             *   小误差 -> 推不动   -> 永远差一点（稳态误差）
             *   大误差 -> 冲过头   -> 目标附近来回撞（limit cycle）
             *
             * 做法：在死区外**叠加一个固定方向的起动力**，把 PID 从
             * 「必须先克服死区」这件事里解放出来，让它只管细调。
             *
             * 迟滞（Hysteresis）：
             *   只有误差反向超过 1.5 倍死区才翻转向，避免在目标点附近抖动。
             * ---------------------------------------------------------- */
            float err = motor->Target_Pos - motor->Now_Angle;
            float comp = 0.0f;

            if (motor->Pos_Enabled != 0U)
            {
                float db = motor->Pos_Deadband;
                float hysteresis = (db > 0.0f) ? (db * 1.5f) : 0.02f;

                if (err > hysteresis)
                {
                    motor->Break_Sign = +1;
                }
                else if (err < -hysteresis)
                {
                    motor->Break_Sign = -1;
                }
                /* 表是按角度分格的，换向直接查另一张表（Up/Down），
                 * 不需要复位 —— 每格的值是独立学到的。 */
                /* 在迟滞带内保持上一次的方向，不来回翻 */

                if ((err > db) || (err < -db))
                {
                    /* 方向分离的补偿值：
                     *   Break_Sign = +1 -> 朝 ang 增大方向走 -> 用 Break_Up
                     *   Break_Sign = -1 -> 朝 ang 减小方向走 -> 用 Break_Down */
                    /* ⚠️ 这里取的是 **ff 偏置相对于基线的偏移量**，不是绝对电流。
                     *    Break_Up/Down  = Adapt_Start + offset
                     *    最终补偿 = 表值 + offset
                     *
                     * 踩过的坑：之前 mag 直接取 Break_Up/Down，后面又被
                     * 表值 `mag = cur` 覆盖 —— 结果是 **ff 命令完全无效**
                     * （自适应开着时永远用表值）。现在改成叠加关系。 */
                    float ff_off = (((motor->Break_Sign > 0) ? motor->Break_Up
                                                             : motor->Break_Down)
                                    - motor->Adapt_Start);
                    float mag = motor->Adapt_Start + ff_off;   /* 无表时的兜底值 */

                    /* ------------------------------------------------------
                     * 自适应爬升
                     * ------------------------------------------------------
                     * 重力矩随角度变化（大臂在 ~1.0 rad 处过零），固定补偿
                     * 不可能全行程都对。这里让它自己爬：
                     *   误差大 + 不动  -> 慢慢加大
                     *   已经在动       -> 停住，记住这个值
                     * ------------------------------------------------------ */
                    if (motor->Adaptive_Enabled != 0U)
                    {
                        float w = motor->Now_Omega;
                        if (w < 0.0f) { w = -w; }

                        float cur = adapt_get(motor, motor->Break_Sign);

                        if ((w < motor->Adapt_Move_Omega) && (motor->Adapt_Paused == 0U))
                        {
                            /* 还没动起来 -> 给**当前角度格子**爬升。
                             *
                             * ⚠️ 但必须限时：如果爬到上限还是不动，说明不是
                             *    "力不够"而是别的原因（卡死/撞限位/重力太大）。
                             *    继续爬会把一个**错误的大值**永久写进表里，
                             *    下次进这一格就猛冲。
                             *    实测踩到：elbow 有一格爬到了 1996。
                             */
                            motor->Adapt_Climb_Ms++;

                            if ((float)motor->Adapt_Climb_Ms <= motor->Adapt_Climb_Max_Ms)
                            {
                                cur += motor->Adapt_Step;
                                if (cur > motor->Adapt_Max) { cur = motor->Adapt_Max; }
                                adapt_set(motor, motor->Break_Sign, cur);
                            }
                            /* 超时：停止爬升，保留当前值（不加也不减） */
                        }
                        else
                        {
                            /* 已经在动 -> 复位爬升计时，并检查"是不是给多了"。
                             *
                             * 判据：速度方向与"朝目标走"的方向一致，且速度超过
                             *       Slack_Omega -> 说明在**冲过头**而不是接近目标
                             *       -> 力给多了 -> 把这一格降下来。
                             *
                             * 这一条专治 down 方向"只增不减爬到上限"的伪影。 */
                            motor->Adapt_Climb_Ms = 0U;

                            int8_t move_dir   = (w > 0.0f) ? +1 : -1;
                            int8_t to_target  = (err > 0.0f) ? +1 : -1;

                            if ((move_dir == to_target) &&
                                (w > motor->Slack_Omega) &&
                                (cur > motor->Adapt_Start))
                            {
                                cur -= motor->Slack_Decay;
                                if (cur < motor->Adapt_Start)
                                {
                                    cur = motor->Adapt_Start;
                                }
                                adapt_set(motor, motor->Break_Sign, cur);
                            }
                        }

                        /* 最终补偿 = 表值 + ff 偏置 */
                        mag = cur + ff_off;
                        motor->Break_Adapt = mag;

                        if (mag < 0.0f) { mag = 0.0f; }
                    }

                    /* ------------------------------------------------------
                     * 主动制动
                     * ------------------------------------------------------
                     * 只有"撤掉补偿"是不够的：**重力自己会加速**。
                     * 实测小臂下放时：撤掉推力后它仍然越走越快 -> 冲过目标。
                     *
                     * 所以这里施加**反向电流**把它拉住，而不是简单归零。
                     *
                     * 律： 制动电流 = -sgn(omega) x (Brake_Current + Brake_Gain x |omega|)
                     *   Brake_Current = 底噪（要能压过静摩擦才拉得住）
                     *   Brake_Gain    = 速度越大制动力越大（比例制动）
                     * 限幅到 Brake_Current x 3，避免高速时制动过猛反向弹回。
                     * ------------------------------------------------------ */
                    if ((motor->Brake_Zone > 0.0f) &&
                        (err < motor->Brake_Zone) && (err > -motor->Brake_Zone))
                    {
                        float w = motor->Now_Omega;

                        if ((w > motor->Brake_Omega) || (w < -motor->Brake_Omega))
                        {
                            float mag_brake = motor->Brake_Current
                                            + motor->Brake_Gain * ((w < 0.0f) ? -w : w);
                            float lim = motor->Brake_Current * 3.0f;
                            if (mag_brake > lim) { mag_brake = lim; }

                            comp = (w > 0.0f) ? -mag_brake : mag_brake;
                            mag  = 0.0f;   /* 标记：已在制动，不再叠加推力 */
                        }
                    }

                    /* 只有没在制动时才套用推力方向；制动时 comp 已是反向值 */
                    if (mag != 0.0f)
                    {
                        comp = mag * (float)motor->Break_Sign;
                    }

                    /* 到位判定：连续在死区内一段时间才算稳定 */
                    motor->Pos_Arrived = 0U;
                    motor->Pos_InBand_Ms = 0U;
                }
                else
                {
                    /* 进入死区：复位爬升计时 */
                    motor->Adapt_Climb_Ms = 0U;

                    /* 进入死区。
                     * 表里的值**保留**（那是学到的东西，不该忘），
                     * 只把当前值缓降一点：下次再进这一格时从稍低处开始爬，
                     * 免得一上来就冲出去。 */
                    if (motor->Adaptive_Enabled != 0U)
                    {
                        float cur = adapt_get(motor, motor->Break_Sign);
                        if (cur > motor->Adapt_Start)
                        {
                            cur -= motor->Adapt_Decay;
                            if (cur < motor->Adapt_Start) { cur = motor->Adapt_Start; }
                            adapt_set(motor, motor->Break_Sign, cur);
                        }
                    }

                    motor->Pos_InBand_Ms++;
                    if (motor->Pos_InBand_Ms >= 200U)   /* 200ms 稳定 = 到位 */
                    {
                        motor->Pos_Arrived = 1U;

                        /* ★ 到位 -> 冻结：输出强制 0、清 PID，彻底停手。
                         * 直接 break 出 case，不再走下面的 pid_out + comp。 */
                        motor->Pos_Frozen = 1U;
                        Dvc_M3508_ForceStop(motor);
                        /* 立刻切到保持电流（小臂需要顶住重力） */
                        motor->Out = motor->Hold_Current;
                        break;
                    }
                }
            }

            motor->Out = pid_out + comp;
            break;
        }

        default:
            motor->Out = 0.0f;
            break;
    }
}

/* ==================================================================
 * 对外接口
 * ================================================================== */

void Dvc_M3508_Init(void)
{
    if (s_inited)
    {
        return;
    }

    for (uint8_t i = 0U; i < BSP_CAN_FRAME_LEN; i++)
    {
        s_cmd_frame[i] = 0U;
    }

    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
        Struct_Dvc_M3508 *m = &s_motors[i];

        /* ⚠️ 用 memset，不要手写逐字节循环。
         *    曾经写成 `for (uint8_t k = 0; k < sizeof(Struct_Dvc_M3508); k++)`：
         *    sizeof 有几百字节，而 k 是 uint8_t —— 拿 uint8_t 跟一个远超 255 的
         *    常量比较是未定义行为，编译器怎么处理都不算错。
         *    加字段把结构体撑大之后就踩到了边界，表现为上电即死（灯不闪、串口无输出）。 */
        memset(m, 0, sizeof(Struct_Dvc_M3508));

        m->Id   = (Enum_Dvc_M3508_Id)(DVC_M3508_ID_1 + i);   /* 电机 0 -> ID 1，电机 1 -> ID 2 */
        m->Mode = DVC_M3508_MODE_OPENLOOP;
        m->Status = DVC_M3508_STATUS_DISABLE;

        /* 安装方向 —— **由"手动顺时针转、看 ang 变化"实测确定**，不是猜的。
         *
         * 约定：**顺时针 -> ang 增大**，且**两个关节必须一致**。
         *
         * 实测数据（zero 后手动把两个关节一起顺时针转）：
         *   肩: rel 0 -> -83769 , ang 0 -> -3.346   (Dir_Sign=+1 时 ang 减小)
         *   肘: rel 1 -> +84860 , ang 0 -> -3.389   (Dir_Sign=-1 时 ang 减小)
         * 两个关节手动顺时针转 ang 都减小 -> 与约定相反 -> 一起翻符号。
         *
         * ⚠️ 为什么必须"两个一起翻"：
         *    Dir_Sign 同时作用于电流输出(motor_output)和角度反馈(update_feedback)。
         *    两个一起翻 = 角度反馈整体反号，而"电流->物理转向"的映射不变，
         *    所以 PID 极性不变（仍是负反馈），不会飞车。
         *    只翻一个会让两个关节行为不一致 -> 逆解和 PID 都会错。
         *
         * ⚠️ 改动后必须实机复验：
         *      1) motor off ; zero
         *      2) 用手把关节【顺时针】推一个角度
         *      3) 敲 motor -> ang 应该【增大】
         *
         * 现场发现不对可以不改代码：敲 `dir <关节> <+|->`（改完要重新 zero）。 */
        m->Dir_Sign = (i == 0U) ? -1 : +1;

        /* 总减速比 = 内置 x 外部。
         * 外部值由用户给定（大臂 14:1、小臂 5.2:1），精确；
         * 目测反推值（257.8 / 96.7）与之吻合（差 3~4%），互为印证。 */
        m->Gear_Ratio = DVC_M3508_BUILTIN_RATE
                      * ((i == 0U) ? DVC_M3508_EXT_RATIO_SHOULDER
                                   : DVC_M3508_EXT_RATIO_ELBOW);

        /* ==============================================================
         * 软限位 —— 按实机行程设置
         * ==============================================================
         * 实测（★ 用户确认）：
         *   折叠位 = 初始位 = **0 rad**（上电即零点，无需手动标定）
         *   大臂行程 = **[0, +1.803]**，展开方向 = **顺时针**（ang 增大）
         *   小臂行程 = **[-3.000, 0]**，展开方向 = **逆时针**（ang 减小）
         *
         * ⚠️ 两个关节的展开方向**相反**（电机装配方向不同）。
         *    Dir_Sign 已各自归正，所以「顺时针 = ang 增大」对两个关节都成立；
         *    但做逆解时要记住：大臂正向展开、小臂负向展开。
         *
         * 这里在实测极限外**各留 0.1 rad 余量**：
         *   软限位要比硬限位**早**触发，这样电机在撞到机械挡块之前就断电，
         *   而不是顶上去硬碰。注释里的实测值才是硬限位。
         *
         * ⚠️ 若现场发现某方向能转得比这更远，用命令改（不用重烧）：
         *      limit 0 -0.1 1.9
         * ============================================================== */
        if (i == 0U)
        {
            (void)Dvc_M3508_SetLimit(m, -0.100f, 1.903f);   /* 大臂: [0, +1.803] + 余量 */
        }
        else
        {
            (void)Dvc_M3508_SetLimit(m, -3.100f, 0.100f);   /* 小臂: [-3.000, 0] + 余量 */
        }

        /* 定点控制默认参数。
         * 起动电流实测：大臂 780（任何角度都是这个量级，说明主要是静摩擦）。
         * 这里取 1000 ≈ 780 x 1.28，留一点余量 —— 太大容易冲过头，
         * 太小则克服不了静摩擦。现场用 `motor ff` 调。 */
        m->Pos_Enabled = 0U;

        /* 死区：粘滞系统必须够大，否则"冲出去 -> 误差反向 -> 重爬 -> 再冲"
         * 来回荡（实测小臂明显）。
         *   大臂(摩擦主导，一动就停): 1 度够
         *   小臂(重力主导，一动就冲): 需要 3 度
         * 现场调： db <关节> <rad> */
        m->Pos_Deadband = (i == 0U) ? 0.017f    /* 大臂 ≈ 1 度 */
                                    : 0.052f;   /* 小臂 ≈ 3 度 */

        /* 死区误差补偿偏置。
         *   大臂实测误差 ±0.01，不需要补 -> 0
         *   小臂实测误差稳定 -0.045（每次都多走）-> 补 0.045 */
        m->Pos_Bias = (i == 0U) ? 0.000f : 0.045f;
        m->Break_Sign    = 0;
        m->Pos_InBand_Ms = 0U;
        m->Pos_Arrived   = 1U;

        /* 死区冻结：上电就是"到位"状态，所以先冻结着。
         * 解冻门限取死区的 1.6 倍 —— 比死区大，留出迟滞，
         * 免得在门限附近反复冻结/解冻。 */
        m->Pos_Frozen       = 1U;
        m->Pos_Release_Band = m->Pos_Deadband * 1.6f;

        /* 冻结保持电流（**带符号**）。
         *   大臂(肩): 0     —— 减速比 268:1，静摩擦足够自锁，不给电也不掉
         *   小臂(肘): -400  —— 减速比 99.86，撑不住重力，必须持续给电流。
         *                    实测"往上动"需要**负**电流（-700 才勉强能动），
         *                    所以保持电流取负值才能顶住重力。
         * ⚠️ 太小顶不住会下滑；太大会把它顶上去。
         * 现场调： hold <关节> <电流>     例: hold 1 -400 */
        m->Hold_Current = (i == 0U) ? 0.0f : -400.0f;

        /* 方向分离的摩擦补偿。
         * 实测：单一值 720 时抬升正常、回零过冲 —— 因为两个方向重力作用相反。
         * 初值都取 720，然后**分别调**：
         *   抬升不够 -> 加大 Break_Up
         *   回程过冲 -> 减小 Break_Down
         * 现场命令： ff <关节> <up> <down> */
        m->Break_Up   = 720.0f;
        m->Break_Down = 720.0f;

        /* 刹车区：接近目标 0.25 rad(14°) 内、角速度超过 0.3 rad/s 就撤补偿。
         * 治回程过冲。现场命令： brake <关节> <zone> <omega> */
        m->Brake_Zone  = 0.25f;
        m->Brake_Omega = 0.30f;

        /* 主动制动参数。
         * 为什么不能只"撤掉补偿"：小臂下放时重力会持续加速，
         * 撤掉推力后仍然越走越快 -> 冲过目标（实测踩到）。
         * 所以必须施加**反向电流**把它拉住。
         *
         * Brake_Current = 400  —— 底噪，要能压过静摩擦才拉得住
         * Brake_Gain    = 200  —— 速度越大制动力越大
         *   例: omega=0.5 -> 400 + 200*0.5 = 500
         *       omega=1.5 -> 400 + 200*1.5 = 700 (上限 1200)
         * 现场调： brakep <关节> <current> <gain> */
        m->Brake_Current = 400.0f;
        m->Brake_Gain    = 200.0f;

        /* 自适应补偿：默认**开启**。
         *
         * 参数依据：
         *   起点 Adapt_Start = 300  —— 明显低于最小起动电流(实测 ~780)，
         *                             从低处往上爬，不会一上来就冲
         *   上限 Adapt_Max   = 2000 —— 安全帽（实测 780 够用，2000 留足余量）
         *   步长 Adapt_Step  = 1.5   —— 1kHz 下每拍加 1.5
         *                             (780-300)/1.5 = 320 拍 = **0.32 秒**爬到
         *                             够快（不像蜗牛），又不至于一步冲出去
         *   动判据 Adapt_Move_Omega = 0.15 rad/s
         *                             —— 超过这个角速度就算"已经在动"
         *
         * 现场调： adapt <关节> <on|off>  /  adaptp <关节> <start> <max> <step> */
        m->Adaptive_Enabled  = 1U;
        m->Adapt_Start       = 300.0f;
        /* 上限从 2000 降到 1400：实测需求最大约 1200，
         * 留一点余量即可。上限太高的话"爬飞"的破坏性太大
         * （实测 elbow 有一格爬到 1996）。 */
        m->Adapt_Max         = 1400.0f;
        m->Adapt_Step        = 1.5f;
        m->Adapt_Decay       = 1.5f * 0.25f;
        m->Adapt_Move_Omega  = 0.15f;
        m->Break_Adapt       = 300.0f;
        m->Adapt_Paused      = 0U;

        /* 停爬判据：连续爬升 1500ms（1500 拍）还没动就停爬。
         * 按步长 1.5 算，1500 拍能爬 2250 —— 远超实际上限，
         * 所以这个超时只在"真的卡住"时才触发。 */
        m->Adapt_Climb_Ms      = 0U;
        m->Adapt_Climb_Max_Ms  = 1500.0f;

        /* "力给多了"判据。
         * Slack_Omega = 0.5 rad/s —— 超过这个速度就算在滑行/冲过头
         * Slack_Decay = 3.0       —— 每次降 3，是爬升步长(1.5)的 2 倍，
         *                            这样"降"能压得住"爬"
         * 现场调： slack <关节> <omega> <decay> */
        m->Slack_Omega = 0.50f;
        m->Slack_Decay = 3.00f;

        /* 补偿表初值。
         *
         * 大臂用**实机学出来的值**（省掉每次上电重新学的时间）。
         * 小臂还没调过，全填爬升起点，让它从零开始学。
         *
         * ⚠️ 表按**绝对关节角**分格，所以这些值只在
         *    「上电时臂在折叠位（ang=0）」的前提下才对得上。 */
        if (i == 0U)
        {
            static const float tbl_up[DVC_M3508_ADAPT_BUCKETS]   = DVC_M3508_TBL_SHOULDER_UP;
            static const float tbl_dn[DVC_M3508_ADAPT_BUCKETS]   = DVC_M3508_TBL_SHOULDER_DOWN;

            for (uint8_t b = 0U; b < DVC_M3508_ADAPT_BUCKETS; b++)
            {
                m->Break_Tbl_Up[b]   = tbl_up[b];
                m->Break_Tbl_Down[b] = tbl_dn[b];
            }
        }
        else
        {
            static const float tbl_up[DVC_M3508_ADAPT_BUCKETS] = DVC_M3508_TBL_ELBOW_UP;
            static const float tbl_dn[DVC_M3508_ADAPT_BUCKETS] = DVC_M3508_TBL_ELBOW_DOWN;

            for (uint8_t b = 0U; b < DVC_M3508_ADAPT_BUCKETS; b++)
            {
                m->Break_Tbl_Up[b]   = tbl_up[b];
                m->Break_Tbl_Down[b] = tbl_dn[b];
            }
        }

        /* 角度环：先用保守参数，实机标定后再调。
         * Out_Max 给速度环的输出上限（rad/s），避免位置误差大时速度目标爆掉。 */
        PID_Init(&m->PID_Angle,
                 6.0f, 0.0f, 0.35f,      /* K_P, K_I, K_D */
                 0.0f,                    /* K_F */
                 0.0f, 12.0f,             /* I_Out_Max, Out_Max（rad/s） */
                 0.001f, 0.0f,            /* D_T, Dead_Zone */
                 0.0f, 0.0f, 0.0f,        /* 变速积分参数，不用 */
                 PID_D_First_ENABLE);

        /* 速度环：输出是电流值，上限就是 C620 满量程。
         * ⚠️ 先给一个**很小的** Out_Max 做安全限幅 —— M3508 力矩对这条臂
         *    过剩很多，直接给满量程一上电就可能把机构扯坏。
         *    实机验证后再逐步放开。 */
        PID_Init(&m->PID_Omega,
                 120.0f, 2.0f, 0.0f,     /* K_P, K_I, K_D */
                 0.0f,
                 2000.0f, 2000.0f,       /* 先限到 2000/16384 ≈ 12% 满量程 */
                 0.001f, 0.0f,
                 0.0f, 0.0f, 0.0f,
                 PID_D_First_DISABLE);

        s_id_map[m->Id] = m;
    }

    s_inited = 1U;
}

Struct_Dvc_M3508 *Dvc_M3508_Get(uint8_t index)
{
    if (index >= MOTOR_COUNT)
    {
        return NULL;
    }
    return &s_motors[index];
}

/**
 * @brief CAN 接收分发。**中断上下文** —— 只拷贝原始字节，不做浮点、不做多圈。
 *
 * 为什么不在中断里做解算：
 *   浮点与多圈累计是几十条指令，而且会和任务侧读同一批字段（需要互斥）。
 *   放在中断里既拖长中断时间，又容易出竞态。所以这里只搬 8 个字节。
 */
void Dvc_M3508_CanRxDispatch(Struct_CAN_Rx_Buffer *rx)
{
    if (rx == NULL)
    {
        return;
    }

    if ((rx->Header.IDE != CAN_ID_STD) || (rx->Header.RTR != CAN_RTR_DATA) ||
        (rx->Header.DLC != BSP_CAN_FRAME_LEN))
    {
        return;
    }

    uint32_t id = rx->Header.StdId;
    if ((id < DVC_M3508_FB_CAN_ID_MIN) || (id > DVC_M3508_FB_CAN_ID_MAX))
    {
        return;   /* 不是电机反馈帧 */
    }

    Struct_Dvc_M3508 *motor = s_id_map[id - DVC_M3508_FB_CAN_ID_MIN + 1U];
    if (motor == NULL)
    {
        return;   /* 这个 ID 没注册电机 */
    }

    /* C620 反馈格式：大端 */
    motor->Rx_Encoder     = (uint16_t)(((uint16_t)rx->Data[0] << 8) | rx->Data[1]);
    motor->Rx_Omega       = (int16_t)(((uint16_t)rx->Data[2] << 8) | rx->Data[3]);
    motor->Rx_Torque      = (int16_t)(((uint16_t)rx->Data[4] << 8) | rx->Data[5]);
    motor->Rx_Temperature = rx->Data[6];
    motor->Rx_Tick        = HAL_GetTick();
    motor->Rx_Seen        = 1U;
    motor->Flag++;
}

void Dvc_M3508_ControlLoop(void)
{
    if (!s_inited)
    {
        return;
    }

    /* 回收发送邮箱并统计真实发送结果。
     * 不做这一步的话，3 个邮箱很快会被"已提交但没回收"的帧占满。 */
    Bsp_Can_PollTx();

    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
        Struct_Dvc_M3508 *m = &s_motors[i];

        update_feedback(m);
        update_online(m);
        run_control(m);
        motor_output(m);
    }

    /* 每拍都发 —— C620 有约 100ms 通信超时保护，停发就会停机。
     * 即使两个电机都离线也照发（全 0 电流），保持链路活着。 */
    (void)Bsp_Can_Send(&hcan1, DVC_M3508_CMD_CAN_ID, s_cmd_frame,
                       BSP_CAN_FRAME_LEN);
}

void Dvc_M3508_SetDirSign(Struct_Dvc_M3508 *motor, int8_t sign)
{
    if (motor != NULL)
    {
        motor->Dir_Sign = (sign < 0) ? -1 : +1;
    }
}

void Dvc_M3508_PosStart(Struct_Dvc_M3508 *motor, float target_rad, float deadband_rad)
{
    if (motor == NULL)
    {
        return;
    }

    /* 应用死区误差补偿偏置：
     *   有效目标 = 用户目标 - Pos_Bias
     * 实测小臂每次都多走 0.045 rad，所以 Pos_Bias 取 0.045 正好抵消。 */
    float eff = target_rad - motor->Pos_Bias;

    motor->Mode           = DVC_M3508_MODE_ANGLE;
    motor->Pos_Enabled    = 1U;
    motor->Target_Pos     = eff;
    motor->Target_Angle   = eff;
    motor->Pos_Deadband   = (deadband_rad > 0.0f) ? deadband_rad : 0.017f;
    motor->Break_Sign     = 0;
    motor->Pos_InBand_Ms  = 0U;
    motor->Pos_Arrived    = 0U;
    motor->Adapt_Paused   = 0U;   /* 新目标 -> 允许继续爬 */

    /* 新目标 -> 解冻，重新接管控制 */
    motor->Pos_Frozen     = 0U;

    /* 解冻门限跟随死区（允许 `db` 改完死区后自动同步） */
    motor->Pos_Release_Band = motor->Pos_Deadband * 1.6f;

    /* 清 PID：否则上一段运动残留的积分会直接把它冲出去 */
    pid_reset(&motor->PID_Angle, motor->Now_Angle);
    pid_reset(&motor->PID_Omega, motor->Now_Omega);
}

void Dvc_M3508_SetHold(Struct_Dvc_M3508 *motor, float current)
{
    if (motor != NULL)
    {
        motor->Hold_Current = current;
    }
}

void Dvc_M3508_SetPosBias(Struct_Dvc_M3508 *motor, float bias_rad)
{
    if (motor != NULL)
    {
        motor->Pos_Bias = bias_rad;
    }
}

void Dvc_M3508_SetDeadband(Struct_Dvc_M3508 *motor, float db_rad)
{
    if ((motor != NULL) && (db_rad > 0.0f))
    {
        motor->Pos_Deadband = db_rad;
        /* 解冻门限跟着死区走，保持 1.6 倍迟滞 */
        motor->Pos_Release_Band = db_rad * 1.6f;
    }
}

void Dvc_M3508_PosStop(Struct_Dvc_M3508 *motor)
{
    if (motor == NULL)
    {
        return;
    }

    motor->Pos_Enabled = 0U;
    motor->Pos_Arrived = 0U;
    motor->Pos_Frozen  = 0U;
    motor->Mode        = DVC_M3508_MODE_OPENLOOP;
    Dvc_M3508_ForceStop(motor);
}

void Dvc_M3508_SetBreakaway(Struct_Dvc_M3508 *motor, float up, float down)
{
    if (motor == NULL)
    {
        return;
    }
    /* 输入是**总补偿量**（直观），内部存成"相对基线的偏移"。
     * 例：ff 1 500 500  ->  表值 + (500 - 300) = 表值 + 200 */
    if (up > 0.0f)   { motor->Break_Up   = up;   }
    if (down > 0.0f) { motor->Break_Down = down; }
}

void Dvc_M3508_ClearAdaptTable(Struct_Dvc_M3508 *motor)
{
    if (motor == NULL) { return; }

    /* "clear" 的语义是**清成爬升起点**（从零学），
     * 所以要绕开出厂表，直接填 Adapt_Start。 */
    for (uint8_t b = 0U; b < DVC_M3508_ADAPT_BUCKETS; b++)
    {
        motor->Break_Tbl_Up[b]   = motor->Adapt_Start;
        motor->Break_Tbl_Down[b] = motor->Adapt_Start;
    }
    motor->Adapt_Paused = 0U;
}

void Dvc_M3508_ResetBucket(Struct_Dvc_M3508 *motor, uint8_t bucket)
{
    if ((motor == NULL) || (bucket >= DVC_M3508_ADAPT_BUCKETS))
    {
        return;
    }
    motor->Break_Tbl_Up[bucket]   = motor->Adapt_Start;
    motor->Break_Tbl_Down[bucket] = motor->Adapt_Start;
}

/** 把补偿表恢复成**出厂初值**（大臂回到实机学到的值，小臂回到爬升起点）。 */
void Dvc_M3508_ResetAdaptTable(Struct_Dvc_M3508 *motor)
{
    if (motor == NULL) { return; }

    /* 用 Id 区分关节：ID1 = 大臂，ID2 = 小臂。两个都有出厂表。 */
    if (motor->Id == DVC_M3508_ID_1)
    {
        static const float tbl_up[DVC_M3508_ADAPT_BUCKETS] = DVC_M3508_TBL_SHOULDER_UP;
        static const float tbl_dn[DVC_M3508_ADAPT_BUCKETS] = DVC_M3508_TBL_SHOULDER_DOWN;

        for (uint8_t b = 0U; b < DVC_M3508_ADAPT_BUCKETS; b++)
        {
            motor->Break_Tbl_Up[b]   = tbl_up[b];
            motor->Break_Tbl_Down[b] = tbl_dn[b];
        }
    }
    else
    {
        static const float tbl_up[DVC_M3508_ADAPT_BUCKETS] = DVC_M3508_TBL_ELBOW_UP;
        static const float tbl_dn[DVC_M3508_ADAPT_BUCKETS] = DVC_M3508_TBL_ELBOW_DOWN;

        for (uint8_t b = 0U; b < DVC_M3508_ADAPT_BUCKETS; b++)
        {
            motor->Break_Tbl_Up[b]   = tbl_up[b];
            motor->Break_Tbl_Down[b] = tbl_dn[b];
        }
    }
    motor->Adapt_Paused = 0U;
}

void Dvc_M3508_DumpAdaptTable(Struct_Dvc_M3508 *motor)
{
    if (motor == NULL) { return; }

    const float pi = 3.14159265f;

    for (uint8_t b = 0U; b < DVC_M3508_ADAPT_BUCKETS; b++)
    {
        /* 格子中心角 */
        float a = -pi + (2.0f * pi) * ((float)b + 0.5f) / (float)DVC_M3508_ADAPT_BUCKETS;

        /* ⚠️ 必须用 App_Console_FmtF 转成字符串：
         *    本工程用 --specs=nano.specs，newlib-nano **不支持 %f**，
         *    直接写 %7.2f 会输出空白（不报错、不警告，极隐蔽）。
         *    这个坑我踩过两次了，见 ARCHITECTURE.md「踩过的坑」第 2 条。 */
        char a_s[16], deg_s[16], up_s[16], dn_s[16];
        App_Console_FmtF(a_s,   (int)sizeof(a_s),   a, 2U);
        App_Console_FmtF(deg_s, (int)sizeof(deg_s), a * 180.0f / pi, 1U);
        App_Console_FmtF(up_s,  (int)sizeof(up_s),  motor->Break_Tbl_Up[b], 0U);
        App_Console_FmtF(dn_s,  (int)sizeof(dn_s),  motor->Break_Tbl_Down[b], 0U);

        Bsp_Serial_Printf("  [%2u] ang=%8s rad (%7s deg)  up=%6s  down=%6s\r\n",
                          (unsigned)b, a_s, deg_s, up_s, dn_s);
    }
}

void Dvc_M3508_SetBrakeParam(Struct_Dvc_M3508 *motor, float current, float gain)
{
    if (motor == NULL) { return; }
    if (current > 0.0f)  { motor->Brake_Current = current; }
    if (gain    >= 0.0f) { motor->Brake_Gain    = gain;    }
}

void Dvc_M3508_SetAnglePid(Struct_Dvc_M3508 *motor,
                           float kp, float ki, float kd, float kf,
                           float i_out_max, float out_max,
                           uint8_t d_first)
{
    if (motor == NULL)
    {
        return;
    }

    Class_PID *pid = &motor->PID_Angle;

    PID_Set_K_P(pid, kp);
    PID_Set_K_I(pid, ki);
    PID_Set_K_D(pid, kd);
    PID_Set_K_F(pid, kf);
    PID_Set_I_Out_Max(pid, i_out_max);
    PID_Set_Out_Max(pid, out_max);

    /* alg_pid.h 无 PID_Set_D_First，只能直接写成员 */
    pid->D_First = (d_first != 0U) ? PID_D_First_ENABLE : PID_D_First_DISABLE;
}

void Dvc_M3508_SetOmegaPid(Struct_Dvc_M3508 *motor,
                           float kp, float ki, float kd, float kf,
                           float i_out_max, float out_max,
                           uint8_t d_first)
{
    if (motor == NULL)
    {
        return;
    }

    Class_PID *pid = &motor->PID_Omega;

    PID_Set_K_P(pid, kp);
    PID_Set_K_I(pid, ki);
    PID_Set_K_D(pid, kd);
    PID_Set_K_F(pid, kf);
    PID_Set_I_Out_Max(pid, i_out_max);
    PID_Set_Out_Max(pid, out_max);

    /* alg_pid.h 无 PID_Set_D_First，只能直接写成员 */
    pid->D_First = (d_first != 0U) ? PID_D_First_ENABLE : PID_D_First_DISABLE;
}

void Dvc_M3508_SetAdaptive(Struct_Dvc_M3508 *motor, uint8_t on)
{
    if (motor != NULL)
    {
        motor->Adaptive_Enabled = (on != 0U) ? 1U : 0U;
        motor->Break_Adapt = motor->Adapt_Start;
    }
}

void Dvc_M3508_SetSlackParam(Struct_Dvc_M3508 *motor, float omega, float decay)
{
    if (motor == NULL) { return; }
    if (omega > 0.0f) { motor->Slack_Omega = omega; }
    if (decay > 0.0f) { motor->Slack_Decay = decay; }
}

void Dvc_M3508_SetAdaptStall(Struct_Dvc_M3508 *motor, float stall_ms)
{
    if ((motor != NULL) && (stall_ms >= 0.0f))
    {
        motor->Adapt_Climb_Max_Ms = stall_ms;
    }
}

void Dvc_M3508_SetAdaptParam(Struct_Dvc_M3508 *motor, float start, float max, float step)
{
    if (motor == NULL)
    {
        return;
    }
    if ((start > 0.0f) && (max > start) && (step > 0.0f))
    {
        motor->Adapt_Start = start;
        motor->Adapt_Max   = max;
        motor->Adapt_Step  = step;

        /* 下降步长按爬升的 1/4 取，让它降得比爬得慢
         * —— 降太快会在目标附近反复"重新爬"，表现为抖动。 */
        motor->Adapt_Decay = step * 0.25f;

        motor->Break_Adapt = start;

        /* 起点变了 -> 表也要按新起点重填 */
        Dvc_M3508_ClearAdaptTable(motor);
    }
}

void Dvc_M3508_SetBrake(Struct_Dvc_M3508 *motor, float zone_rad, float omega_brake)
{
    if (motor != NULL)
    {
        motor->Brake_Zone  = (zone_rad > 0.0f) ? zone_rad : 0.0f;
        motor->Brake_Omega = (omega_brake > 0.0f) ? omega_brake : 0.3f;
    }
}

uint8_t Dvc_M3508_SetLimit(Struct_Dvc_M3508 *motor, float min_rad, float max_rad)
{
    if (motor == NULL)
    {
        return 1U;
    }

    /* 区间必须有效，且宽度小于一圈。
     * 传感器量程只有 ±360°，区间比一圈还宽就等于没有限位。 */
    if (min_rad >= max_rad)
    {
        return 1U;
    }
    /* 区间不超过**整圈**。等于 2π 也允许（关节能转满圈的场合）。
     * 超过 2π 就没意义了 —— 单圈编码器无法分辨第几圈。 */
    if ((max_rad - min_rad) > (2.0f * 3.14159265f + 0.001f))
    {
        return 1U;
    }

    motor->Limit_Min = min_rad;
    motor->Limit_Max = max_rad;
    motor->Limit_Hit = 0U;
    return 0U;
}

void Dvc_M3508_SetZero(Struct_Dvc_M3508 *motor)
{
    if (motor == NULL)
    {
        return;
    }

    /* 把零点参考对齐到"当前位置"。
     * 下一拍 update_feedback() 算出 Relative_Encoder = 0 -> Now_Angle = 0。 */
    motor->Zero_Encoder = motor->Total_Encoder;

    /* 顺手把 PID 状态清掉：换了零点之后，旧积分/旧微分项都是错的，
     * 留着会让电机在零点附近抖一下。 */
    pid_reset(&motor->PID_Angle, 0.0f);
    pid_reset(&motor->PID_Omega, 0.0f);
}

void Dvc_M3508_SetZeroAll(void)
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
        Dvc_M3508_SetZero(&s_motors[i]);
    }
}

void Dvc_M3508_ForceStop(Struct_Dvc_M3508 *motor)
{
    if (motor == NULL)
    {
        return;
    }

    motor->Target_Angle  = 0.0f;
    motor->Target_Omega  = 0.0f;
    motor->Target_Torque = 0.0f;
    motor->Out           = 0.0f;

    pid_reset(&motor->PID_Angle, motor->Now_Angle);
    pid_reset(&motor->PID_Omega, motor->Now_Omega);

    motor_output(motor);
}

void Dvc_M3508_ForceStopAll(void)
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
        Dvc_M3508_ForceStop(&s_motors[i]);
    }
}

void Dvc_M3508_SetMode(Struct_Dvc_M3508 *motor, Enum_Dvc_M3508_Mode mode)
{
    if (motor != NULL)
    {
        motor->Mode = mode;
    }
}

void Dvc_M3508_SetTargetAngle(Struct_Dvc_M3508 *motor, float rad)
{
    if (motor != NULL)
    {
        motor->Target_Angle = rad;
    }
}

void Dvc_M3508_SetTargetOmega(Struct_Dvc_M3508 *motor, float rad_per_s)
{
    if (motor != NULL)
    {
        motor->Target_Omega = rad_per_s;
    }
}

void Dvc_M3508_SetOut(Struct_Dvc_M3508 *motor, float current)
{
    if (motor != NULL)
    {
        /* 由 motor_output() 负责钳位到 ±16384 并防 NaN */
        motor->Out = current;
    }
}
