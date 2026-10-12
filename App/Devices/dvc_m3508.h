/**
 * @file    dvc_m3508.h
 * @brief   器件驱动：DJI M3508 无刷减速电机 + C620 电调（CAN 控制）。
 *
 * 移植自 D:\RM\RC\User\dvc_motor.c，按本工程情况做了精简：
 *   - 只支持 M3508/C620（RC 那份还支持 GM6020，本工程用不到）
 *   - 只支持两个电机（肩、肘）
 *
 * ------------------------------------------------------------------
 * 协议要点（这是理解本模块的前提）
 * ------------------------------------------------------------------
 * C620 **只接受电流（力矩）指令，没有位置模式**。
 * 所以位置环 / 速度环全部要在本板自己跑 —— 这就是为什么有 PID。
 *
 * 下发：ID 0x200，8 字节 = 4 个 int16 大端，依次对应电机 ID 1~4。
 *       本工程用 ID 1、2，所以只占用字节 0~3。
 * 反馈：ID 0x201~0x204（对应电机 ID 1~4），8 字节：
 *       [0..1] 机械角度 0~8191   [2..3] 转速 rpm   [4..5] 实际转矩
 *       [6] 温度 ℃              [7] 保留
 *
 * ⚠️ C620 有**通信超时保护**：约 100ms 收不到指令帧就停机。
 *    所以控制周期必须稳定地发 0x200，不能"没动作就不发"。
 *
 * ⚠️ M3508 内置 19.2:1 行星减速，但**编码器是单圈增量**：
 *    输出轴转半圈就已经走过 9.6 圈，所以**上电无法知道关节绝对角**，
 *    必须做开机回零。多圈累计（Total_Round）只在本次上电内有效。
 */

#ifndef DVC_M3508_H
#define DVC_M3508_H

#ifdef __cplusplus
extern "C" {
#endif

#include "alg_pid.h"
#include "bsp_can.h"

/** M3508 **内置**减速比 = 3591/187 ≈ 19.2032 */
#define DVC_M3508_BUILTIN_RATE (3591.0f / 187.0f)

/**
 * **编码器(转子) -> 关节** 的总减速比。
 *
 * 传动链：转子 -> 内置 19.2032 -> **外部减速器** -> 关节
 * 编码器装在内置减速之后，所以外部减速器**也要除进去**。
 *
 * 实测标定（`ratio` 命令 + 目测角度，两次测量互相印证）：
 *   大臂: 显示 21.092 rad / 目测 90°  -> 推算 257.8   (14 x 19.2032 = 268.8, 差 4%)
 *   小臂: 显示  7.915 rad / 目测 90°  -> 推算  96.7   (5.2 x 19.2032 =  99.9, 差 3%)
 *
 * 这里用**用户给定的外部减速比**（精确值），不用目测反推值。
 * 若要现场校准，可敲 `ratio` 对照。
 */
#define DVC_M3508_EXT_RATIO_SHOULDER 14.0f
#define DVC_M3508_EXT_RATIO_ELBOW     5.2f

/** 关节一圈（编码器计数）= 8192(转子一圈) x 总减速比 */
#define DVC_M3508_COUNT_PER_JOINT_REV(gear) \
    ((float)DVC_M3508_ENCODER_PER_ROUND * (gear))

/** 编码器每圈计数（16 位磁编码器，输出轴一圈 8192 计数）。 */
#define DVC_M3508_ENCODER_PER_ROUND 8192

/** 电流指令满量程：±16384 对应 ±20A（C620 规格）。 */
#define DVC_M3508_OUTPUT_MAX 16384

/** rpm -> rad/s */
#define DVC_M3508_RPM_TO_RADPS (2.0f * 3.14159265f / 60.0f)

/**
 * 连续多少毫秒收不到反馈才判离线。
 *
 * ⚠️ 不要设得太激进。电调反馈与 STM32 的 tick 是两套独立时钟，
 *    同频时会有"节拍错位"，偶发 2~3 拍空档就会误判离线 → 清 PID、清目标。
 *    20ms 在 1kHz 反馈下等于容忍连续 20 帧丢失，真掉线也能 20ms 内停车。
 */
#define DVC_M3508_OFFLINE_MS 20U

/* ======================================================================
 * 补偿表出厂初值 —— 实机学出来的（省得每次上电重新学）
 * ======================================================================
 * 表按**绝对关节角**分格（-π..+π 均分 15 格，每格 24°）。
 * 大臂折叠位 = ang 0 = 第 7 格，所以只有在折叠位标零后这些值才对得上。
 *
 * 数据来源：实机跑 `pos 0 ...` 多轮后 `table 0` 读出的值。
 * 注意这些值是"碰巧记住的一次成功值"，不是精确的物理量 ——
 * 用作初值能省掉重新学习的时间，但**仍会继续自适应修正**。
 *
 * 左半部分（0~6 格，负角度）大臂到不了，填 Adapt_Start 即可。
 * ====================================================================== */
#define DVC_M3508_TBL_SHOULDER_UP   { 300, 300, 300, 300, 300, 300, 300, \
                                     1250, 357, 924, 402, 554, 300, 300, 300 }
#define DVC_M3508_TBL_SHOULDER_DOWN { 300, 300, 300, 300, 300, 300, 300, \
                                      300, 916, 411, 1224, 348, 300, 300, 300 }

/* ===== 小臂 (elbow) 补偿表 ===== */
/*
 * 来源：实机跑 `pos 1 ...` 多轮后 `export 1` 读出。
 *
 * ⚠️ 注意这份表的局限（用户实测发现）：
 *    - `up` 只有 3 格有值（[0]~[2]），其余是爬升起点 300
 *    - `down` 有值的格集中在 [1]~[6]
 *    - 小臂的**静态定位精度主要还是靠 `ff` 固定偏置 + `bias` 位置偏置**，
 *      这张表贡献有限。保留它是为了极端角度下有一点自适应缓冲。
 *
 * 有效区间：小臂行程 [-3.000, 0] rad，对应格 [0]~[7]；
 *           [8]~[14]（0 rad 以上）小臂到不了，填起点即可。
 */
#define DVC_M3508_TBL_ELBOW_UP   { \
                                      573,  510,  399,  300,  300, \
                                      300,  300,  300,  300,  300, \
                                      300,  300,  300,  300,  300 }

#define DVC_M3508_TBL_ELBOW_DOWN { \
                                      300,  342,  349,  360,  357, \
                                      820,  935,  300,  300,  300, \
                                      300,  300,  300,  300,  300 }

/** 自适应补偿表的角度分格数（按整圈 -π..+π 均分）。 */
#define DVC_M3508_ADAPT_BUCKETS 15U

/** 电机在 0x200 帧里的位置（1~4）。必须与 C620 上设的 ID 一致。 */
typedef enum
{
    DVC_M3508_ID_1 = 1,   /* 反馈帧 0x201，占 0x200 的字节 0~1 */
    DVC_M3508_ID_2 = 2,   /* 反馈帧 0x202，占 0x200 的字节 2~3 */
    DVC_M3508_ID_3 = 3,
    DVC_M3508_ID_4 = 4,
} Enum_Dvc_M3508_Id;

typedef enum
{
    DVC_M3508_STATUS_DISABLE = 0,
    DVC_M3508_STATUS_ENABLE,
} Enum_Dvc_M3508_Status;

typedef enum
{
    DVC_M3508_MODE_OPENLOOP = 0,   /* 直接给电流：Out 由调用方通过 SetOut 设定 */
    DVC_M3508_MODE_OMEGA,          /* 速度闭环 */
    DVC_M3508_MODE_ANGLE,          /* 位置闭环（角度环 -> 速度环 -> 电流，两级级联） */
} Enum_Dvc_M3508_Mode;

typedef struct
{
    Enum_Dvc_M3508_Id   Id;
    Enum_Dvc_M3508_Mode Mode;

    /**
     * 安装方向符号：+1 = 正向，-1 = 反向（电机装反了）。
     *
     * 作用：把「硬件方向」统一成「物理方向约定」——
     *   **正值电流 -> 关节正向转 -> Now_Angle 增大**
     *
     * ⚠️ 必须**同时**作用于电流输出和角度反馈，只翻一个会让 PID 变成正反馈。
     *    只翻电流：给正电流角度反而减小 -> PID 误差越修越大 -> 飞车。
     */
    int8_t Dir_Sign;

    /** **编码器(转子) -> 关节** 的总减速比（含内置与外置）。 */
    float Gear_Ratio;

    /* ---- 软限位（rad） ----
     * 角度超出 [Limit_Min, Limit_Max] 时，控制环会**立刻把该关节电流清零**。
     * 这是位置环失控时的最后一道防线 —— PID 参数不对时靠它兜住机构。 */
    float Limit_Min;
    float Limit_Max;
    uint8_t Limit_Hit;     /* 1 = 当前处于越界状态（已被限位切断输出） */

    /* ==============================================================
     * 定点控制（position mode）—— 针对**粘滞系统**设计
     * ==============================================================
     * 实测：静摩擦极大，任何角度不加电都能自锁；输出 < ~780 完全不动。
     * => 不能用普通 PID：小误差推不动（稳态误差），推过头又冲出去（振荡）。
     *
     * 结构：**死区 + 摩擦补偿**
     *   |error| <= Deadband      -> 视为到位，只走 PID（通常输出很小）
     *   某方向 = 向目标 · Breakaway_Current  -> 直接叠加一个"起动力"
     *   再叠加 PID 的细调
     * ============================================================== */
    uint8_t Pos_Enabled;         /* 1 = 位置模式生效 */
    float   Target_Pos;          /* 目标角度 rad */
    float   Pos_Deadband;        /* 死区半宽 rad */
    int8_t  Break_Sign;          /* 起动力方向（带迟滞，防抖） */
    uint32_t Pos_InBand_Ms;      /* 已在死区内持续多少毫秒（到位判定） */

    /* ------------------------------------------------------------------
     * 死区冻结
     * ------------------------------------------------------------------
     * 进入死区后**完全停手**：输出强制 0、不再跑 PID。
     *
     * 为什么必须冻结：
     *   原来进死区只是把摩擦补偿清零，PID 仍在跑。误差小但非零 ->
     *   积分慢慢累积 -> 涨到能推动了 -> 冲出去 -> 误差反向 -> 再累积
     *   -> **关节在目标附近持续抖动**（实测现象）。
     *
     * 冻结时输出 0 是安全的：本机构静摩擦极大，不给电也能自锁。
     *
     * 解冻条件：误差超过 Release_Band（比死区大，留迟滞），
     *           说明真的被外力推动了，才重新接管。
     * ------------------------------------------------------------------ */
    uint8_t Pos_Frozen;          /* 1 = 已冻结（到位停手） */
    float   Pos_Release_Band;    /* 解冻门限 rad（应 >= 死区） */

    /* ------------------------------------------------------------------
     * 冻结保持电流
     * ------------------------------------------------------------------
     * 冻结时默认输出 0。但**小臂静摩擦不够自锁**（减速比 99.86 撑不住重力），
     * 输出 0 会让它慢慢下滑。所以要给一个小的保持电流顶住重力。
     *
     * Hold_Current = 0  -> 冻结时输出 0（大臂用这个，它自锁得住）
     * Hold_Current > 0  -> 冻结时输出该电流（小臂用）
     *
     * ⚠️ 保持电流太小顶不住会下滑，太大会顶出去。从小往大试。
     *    现场命令： hold <关节> <电流>
     * ------------------------------------------------------------------ */
    float   Hold_Current;
    uint8_t Pos_Arrived;         /* 1 = 已到位 */

    /* ------------------------------------------------------------------
     * 摩擦/重力补偿 —— **方向分离**
     * ------------------------------------------------------------------
     * 为什么不能用单一值：
     *   大臂抬升(0 -> 0.3)要对抗重力，需要大电流；
     *   下落(0.3 -> 0)重力帮忙，同样电流就会冲过头。
     *   实测：ff=720 时抬升正常，但回零过冲。
     *
     * 所以拆成两个：
     *   Break_Up   = ang 增大方向（大臂=抬升，对抗重力）
     *   Break_Down = ang 减小方向（大臂=下落，重力帮忙）
     * ------------------------------------------------------------------ */
    float   Break_Up;
    float   Break_Down;

    /* ------------------------------------------------------------------
     * 自适应补偿（推荐启用）
     * ------------------------------------------------------------------
     * 为什么需要：
     *   实测发现大臂在 ang ≈ 1.0 rad 附近**重力矩过零** ——
     *   1.0 以下重力帮忙（小电流就动），1.0 以上重力对抗（要大电流）。
     *   固定的 Break_Up/Down 不可能在全行程都对：调好一段，另一段就错。
     *
     * 做法（不依赖质量/质心模型）：
     *   误差大但不动    -> 补偿值**慢慢加大**（爬升）
     *   一旦检测到在动  -> 停止加大，记住这个值
     *   接近目标        -> 补偿值**缓降**，下次重新爬
     *
     * 这样每个角度、每个方向都会自动学到刚好的值。
     * ------------------------------------------------------------------ */
    uint8_t Adaptive_Enabled;
    float   Break_Adapt;         /* 当前实际使用的补偿值（从表里取） */
    float   Adapt_Start;         /* 爬升起点（应略低于最小起动电流） */
    float   Adapt_Max;           /* 爬升上限（安全帽） */
    float   Adapt_Step;          /* 每次爬升的步长（1kHz 下每拍加一次） */
    float   Adapt_Decay;         /* 到位后每次缓降的步长 */
    float   Adapt_Move_Omega;    /* 判定"已经在动"的角速度门限 rad/s */

    /* ==================================================================
     * 按角度索引的补偿表 —— 解决"重力矩随角度变化/换向"
     * ==================================================================
     * 为什么不能用一个标量：
     *   1) 机构接近垂直时重力矩**过零并换向** —— 同一运动方向在不同
     *      角度下要求的补偿是相反的，一个标量必然有一段是错的。
     *   2) 小臂装在大臂上，大臂一动小臂的重力矩就变（**关节耦合**）。
     *
     * 做法：把关节行程按角度分成 N 格，每格**独立学习、独立记住**
     *       上下两个方向的补偿值。角度变了自动落到另一格，
     *       那格里的值就是那个姿态学过的 —— 耦合问题自然消解。
     *
     * 每格分 12°（180°/15 格），对 268:1 的臂足够细。
     * ================================================================== */
    float   Break_Tbl_Up[DVC_M3508_ADAPT_BUCKETS];
    float   Break_Tbl_Down[DVC_M3508_ADAPT_BUCKETS];
    uint8_t Adapt_Paused;        /* 1 = 本次到位后不再爬（避免目标附近反复爬升抖动） */
    uint32_t Adapt_Climb_Ms;     /* 本格已连续爬升多少毫秒（防爬飞） */
    float   Adapt_Climb_Max_Ms;  /* 连续爬升超过这么久还没动 -> 停爬（认为卡住） */

    /* ------------------------------------------------------------------
     * "力给多了"的判据 —— 治 down 方向只增不减
     * ------------------------------------------------------------------
     * 实测缺陷：小臂 down 方向（重力帮忙）的补偿值**只增不减**，
     * 每次都爬到上限（1996 / 1202 / 1400），永远不收敛。
     *   原因：学习规则只有"不动就爬"，没有"给多了就降"。
     *         下行几乎总在动，但粘滑循环里总有卡住的瞬间 -> 那几拍就爬。
     *
     * 修法：滑行太快就说明力给多了 -> 把这一格降下来。
     *   判据用 |omega| 与误差方向的**积**（同向滑行 = 冲过头）。
     *   Slack_Omega = 触发降值的角速度门限
     *   Slack_Decay = 每次降多少（应比 Adapt_Step 大，才压得住爬升）
     * ------------------------------------------------------------------ */
    float   Slack_Omega;
    float   Slack_Decay;

    /* ------------------------------------------------------------------
     * 死区误差补偿偏置（rad）
     * ------------------------------------------------------------------
     * 粘滞系统的"死区误差"：误差小到一定程度就推不动了，
     * 于是**永远差一点**，停稳位置与目标有个固定差。
     *
     * 实测小臂：误差稳定在 -0.045 rad（每次都多走 0.045）。
     * 既然是**固定偏置**（不是随机误差），就可以软件补偿掉：
     *
     *     有效目标 = 用户目标 - Pos_Bias
     *
     * Pos_Bias = 0.045 时，有效目标比用户目标小 0.045，
     * 正好抵消"多走 0.045"。
     *
     * 现场调： bias <关节> <rad>
     * ------------------------------------------------------------------ */
    float   Pos_Bias;

    /* 刹车区：接近目标时若还在快速移动，提前撤掉补偿。
     * 单位 rad。0 = 关闭刹车。 */
    float   Brake_Zone;
    float   Brake_Omega;         /* 制动判据：|角速度| 超过它就制动 (rad/s) */
    float   Brake_Current;       /* 制动底噪电流（要能压过静摩擦才拉得住） */
    float   Brake_Gain;          /* 比例制动增益：brake = -Brake_Gain * omega */

    /* ---- 以下字段由 ISR 写入（各字段 ≤32 位、对齐访问，读写原子） ---- */
    volatile uint32_t Rx_Tick;          /* 最后一次收到反馈的 HAL tick */
    volatile uint8_t  Rx_Seen;          /* 是否收到过反馈 */
    volatile uint32_t Flag;             /* 收到新帧的计数 */
    volatile uint16_t Rx_Encoder;       /* 机械角度 0~8191 */
    volatile int16_t  Rx_Omega;         /* 转速 rpm */
    volatile int16_t  Rx_Torque;        /* 实际转矩（电流标度） */
    volatile uint16_t Rx_Temperature;   /* 温度 ℃ */

    /* ---- 以下字段由任务写入：在线判定 + 多圈解算 ---- */
    uint32_t Offline_Ms;                /* 距上次反馈的毫秒数 */
    uint16_t Pre_Encoder;
    int32_t  Total_Round;               /* 多圈累计（仅本次上电内有效） */
    int32_t  Total_Encoder;             /* 上电以来的绝对计数（含多圈） */
    int32_t  Zero_Encoder;              /* 零点参考：Total_Encoder 等于它时关节角为 0 */
    int32_t  Relative_Encoder;          /* Total_Encoder - Zero_Encoder */

    Enum_Dvc_M3508_Status Status;
    float Now_Angle;                    /* 关节角 rad（已除减速比、已减零点） */
    float Now_Omega;                    /* 关节角速度 rad/s */
    float Now_Torque;
    uint8_t Now_Temperature;

    /* ---- 目标与输出 ---- */
    float Target_Angle;
    float Target_Omega;
    float Target_Torque;
    float Out;                          /* 最终写进 0x200 帧的电流值 */

    Class_PID PID_Angle;
    Class_PID PID_Omega;
} Struct_Dvc_M3508;

/** 初始化两个电机对象。在 osKernelStart() 之前调用一次。 */
void Dvc_M3508_Init(void);

/** 取第 index 个电机（0 = 第一个）。越界返回 NULL。 */
Struct_Dvc_M3508 *Dvc_M3508_Get(uint8_t index);

/**
 * @brief 设置安装方向。sign > 0 为正向，sign < 0 为反向。
 *
 * 什么时候要改：点动时发现「给正电流，关节往负方向转 / 角度反而减小」，
 * 就把该关节设成反向。改完记得重新 `zero`（零点定义跟着一起翻）。
 */
void Dvc_M3508_SetDirSign(Struct_Dvc_M3508 *motor, int8_t sign);

/** 注册为 Bsp_Can_Init() 的接收回调。**在中断上下文运行**。 */
void Dvc_M3508_CanRxDispatch(Struct_CAN_Rx_Buffer *rx);

/**
 * @brief 1kHz 控制周期调用：在线判定 + 三环控制 + 发出 0x200 帧。
 *
 * ⚠️ 即使没有动作也会发帧（全 0 电流），因为 C620 有 100ms 通信超时保护。
 *    内部会顺带回收发送邮箱（Bsp_Can_PollTx）。
 */
void Dvc_M3508_ControlLoop(void);

/**
 * @brief 把**当前位置**设为关节零点（Now_Angle 立刻变 0）。
 *
 * 用途：没有限位开关时的回零手段 —— 手动把关节摆到机械零位，再敲 `zero`。
 *
 * ⚠️ 只在本次上电有效，不持久化。因为上电位置本身就不确定
 *    （M3508 编码器是单圈增量，上电不知道关节在哪），
 *    存下来的零点下次上电也对不上。
 */
void Dvc_M3508_SetZero(Struct_Dvc_M3508 *motor);

/** 把所有关节的当前位置设为零点。 */
void Dvc_M3508_SetZeroAll(void);

/**
 * @brief 设置软限位（rad）。角度超出 [min_rad, max_rad] 就切断该关节输出。
 *
 * ⚠️ 传感器量程只有 ±360°：**限位区间必须小于 2π**，否则失去保护意义。
 *    本函数会拒绝宽度 >= 2π 的设置并返回 1。
 *
 * @return 0 = 设置成功，1 = 参数非法（区间过宽或 min >= max）
 */
uint8_t Dvc_M3508_SetLimit(Struct_Dvc_M3508 *motor, float min_rad, float max_rad);

/* ---- 定点控制 ---- */

/**
 * @brief 开始位置闭环：走到目标角度并保持。
 * @param deadband_rad        死区半宽（建议 0.017 rad ≈ 1°）
 * @param breakaway_current   摩擦补偿电流（建议取实测起动电流的 1.1~1.3 倍）
 */
void Dvc_M3508_PosStart(Struct_Dvc_M3508 *motor, float target_rad, float deadband_rad);

/** 设死区误差补偿偏置（rad）。有效目标 = 用户目标 - bias。 */
void Dvc_M3508_SetPosBias(Struct_Dvc_M3508 *motor, float bias_rad);

/**
 * @brief 设冻结保持电流（**带符号**）。
 *
 * 冻结时输出这个电流顶住重力。0 = 不给（自锁的关节用）。
 * ⚠️ 符号很重要：小臂用 -X 才顶得住（它往上的方向需要负电流）。
 */
void Dvc_M3508_SetHold(Struct_Dvc_M3508 *motor, float current);

/** 现场调死区（rad）。粘滞系统需要足够大的死区才不会来回荡。 */
void Dvc_M3508_SetDeadband(Struct_Dvc_M3508 *motor, float db_rad);

/** 退出位置模式（回到开环，输出归零）。 */
void Dvc_M3508_PosStop(Struct_Dvc_M3508 *motor);

/** 现场调摩擦补偿电流（不用重烧）。 */
/** 现场调摩擦补偿（两个方向分别设）。current 必须 > 0。 */
void Dvc_M3508_SetBreakaway(Struct_Dvc_M3508 *motor, float up, float down);

/** 设刹车区（rad）。接近目标 |err| < zone 且 |omega| > omega_brake 时撤掉补偿。 */
void Dvc_M3508_SetBrake(Struct_Dvc_M3508 *motor, float zone_rad, float omega_brake);

/** 设制动强度：底噪电流 / 比例增益。 */
void Dvc_M3508_SetBrakeParam(Struct_Dvc_M3508 *motor, float current, float gain);

/**
 * @brief 现场调角度环（PID_Angle）参数，不用重烧。
 *
 * ⚠️ alg_pid.h 没有 PID_Set_D_First，d_first 直接写进 D_First 成员
 *    （0 = 微分先行关，非 0 = 开）。
 * motor 为 NULL 时直接返回。
 */
void Dvc_M3508_SetAnglePid(Struct_Dvc_M3508 *motor,
                           float kp, float ki, float kd, float kf,
                           float i_out_max, float out_max,
                           uint8_t d_first);

/** 现场调速度环（PID_Omega）参数。参数同 Dvc_M3508_SetAnglePid。 */
void Dvc_M3508_SetOmegaPid(Struct_Dvc_M3508 *motor,
                           float kp, float ki, float kd, float kf,
                           float i_out_max, float out_max,
                           uint8_t d_first);

/** 开关自适应补偿。 */
void Dvc_M3508_SetAdaptive(Struct_Dvc_M3508 *motor, uint8_t on);

/** 现场调"力给多了"判据：滑行角速度门限 / 每次降值步长。 */
void Dvc_M3508_SetSlackParam(Struct_Dvc_M3508 *motor, float omega, float decay);

/** 现场调自适应"卡住判据"：连续爬升超过多少毫秒还没动就停止爬（防爬飞）。 */
void Dvc_M3508_SetAdaptStall(Struct_Dvc_M3508 *motor, float stall_ms);

/** 现场调自适应参数：起点 / 上限 / 爬升步长。 */
void Dvc_M3508_SetAdaptParam(Struct_Dvc_M3508 *motor, float start, float max, float step);

/** 清空补偿表（全填爬升起点），从零重新学。 */
void Dvc_M3508_ClearAdaptTable(Struct_Dvc_M3508 *motor);

/** 恢复**出厂表**（大臂回到实机学到的初值，其余填爬升起点）。 */
void Dvc_M3508_ResetAdaptTable(Struct_Dvc_M3508 *motor);

/** 重置**单个格子**（清掉爬飞的坏值）。bucket 越界会被忽略。 */
void Dvc_M3508_ResetBucket(Struct_Dvc_M3508 *motor, uint8_t bucket);

/** 打印补偿表（现场看学到了什么）。 */
void Dvc_M3508_DumpAdaptTable(Struct_Dvc_M3508 *motor);

/** 立即停止：清目标、清 PID、输出 0，并把 0 写进发送帧。 */
void Dvc_M3508_ForceStop(Struct_Dvc_M3508 *motor);

/** 停止全部电机。 */
void Dvc_M3508_ForceStopAll(void);

/* ---- 目标设置 ---- */
void Dvc_M3508_SetMode(Struct_Dvc_M3508 *motor, Enum_Dvc_M3508_Mode mode);
void Dvc_M3508_SetTargetAngle(Struct_Dvc_M3508 *motor, float rad);
void Dvc_M3508_SetTargetOmega(Struct_Dvc_M3508 *motor, float rad_per_s);
void Dvc_M3508_SetOut(Struct_Dvc_M3508 *motor, float current);

#ifdef __cplusplus
}
#endif

#endif /* DVC_M3508_H */
