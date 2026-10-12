#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

/*
 * ============================================================================
 *                        ★ 调 参 总 表 ★
 * ----------------------------------------------------------------------------
 * 整个工程要调的东西**全部集中在这一个文件里**（配套的初值/表在 app_config.c）。
 * 其它 .c 文件只是"引用"，不需要去翻。
 *
 *   第 0 节  运行模式（二选一：机械臂 / 单电机调试）
 *   第 1 节  结构开关（改了必须重新编译；其余同样是改完要重编）
 *   第 2 节  电机标定：方向 + 减速比          ← 换电机/减速组/接线时改这里
 *   第 3 节  电机控制环参数                    ← 调刚度、跟手、抖动改这里
 *   第 4 节  舵机参数                          ← 行程、脉宽、平滑速度
 *   第 5 节  数据类型（表和变量用，一般不用动）
 *   第 6 节  运行时可调的表和变量（定义在 app_config.c，可在 Ozone 里在线改）
 *   第 7 节  X42 步进方案（已停用，保留备用）
 *
 * 记号说明：
 *   【要重编】= 改完必须重新编译烧录
 *   【在线】  = 在 Ozone 里改，下一条命令/立刻就生效，不用重烧
 * ============================================================================
 */

/* ==========================================================================
 * 第 0 节  运行模式【要重编】
 * --------------------------------------------------------------------------
 *   MOTOR_MODE_ARM  (3)：串口命令驱动机械臂三姿态（当前使用）
 *                          0x01 待机 / 0x02 竖直 / 0x03 夹取，姿态表见 arm_poses
 *   MOTOR_MODE_SPIN (1)：单电机持续单向旋转，转速见 motor_spin_rpm
 *   MOTOR_MODE_STEP (2)：单电机以当前位置为基准转指定角度，见 motor_step_degrees
 *   MOTOR_MODE_POS  (0)：单电机绝对定位到指定编码器值
 * ========================================================================== */
#define MOTOR_MODE_SPIN 1
#define MOTOR_MODE_STEP 2
#define MOTOR_MODE_POS  0
#define MOTOR_MODE_ARM  3
#define MOTOR_MODE      MOTOR_MODE_ARM

/* ==========================================================================
 * 第 1 节  结构开关【要重编】
 * ========================================================================== */

/* 舵机总开关。关掉后 TIM1/TIM8 不再输出，也就不会和别的功能抢引脚。 */
#define APP_SERVO_ENABLED 1
/* 实际接了几个舵机（= servo_config[] / servo_04_deg_* / servo_boot_deg_* 的个数） */
#define APP_SERVO_COUNT 3U

/*
 * 姿态（串口命令）条数：命令 0x01 ~ 0x0N 对应 arm_poses[0] ~ [N-1]。
 * 现在是 11 条（0x01 ~ 0x0B）：
 *   0x01 待机 / 0x02 竖直 / 0x03 夹取   —— 整条姿态
 *   0x04 ~ 0x07                          —— 只动三个舵机，不动大臂小臂
 *   0x08 ~ 0x0B                          —— 整条姿态（和 0x01 同类）
 * 想加姿态：在 app_config.c 的表里加一行 + 把这个数改大，命令解析自动放宽。
 * ⚠ 命令号是**连续的字节**：0x01…0x09、0x0A、0x0B。要跳到 0x10 就得把中间
 *   那几条也补上（这个数要设成 0x11 = 17），否则那个字节会被当成无效命令忽略。
 */
#define ARM_POSE_COUNT 11U

/*
 * 命令输入用哪个串口：
 *   1 = USART1（PB7=RX / PA9=TX，C 板丝印 “UART2”）
 *   6 = USART6（PG9=RX / PG14=TX，C 板丝印 “UART1”）
 * 现场实际接的是 USART6（丝印 UART1），所以填 6。
 */
#define APP_COMMAND_UART 6

/*
 * 小臂 X42 步进轴是否启用。
 * 【已停用】小臂已改成第二个 M3508（挂在 CAN1，电调 ID2）。
 * ⚠ 打开前注意：TIM1 现在整块给舵机用了，两套会抢 PE9。
 */
#define APP_STEPPER_ENABLED 0

/* --------------------------------------------------------------------------
 * 任务完成应答
 * --------------------------------------------------------------------------
 * 一条串口命令执行完之后（该动的轴都到位、该转的舵机也转到位），
 * 往命令串口回一个字节，主机收到就知道这条命令做完了。
 *
 * 回什么字节：APP_DONE_REPORT_BYTE。这里是十六进制写法，0x66 = 字符 'f'。
 *   ⚠ 如果你要的是十进制的 66，那就是 0x42。
 *
 * APP_DONE_REPORT_ON_BOOT：上电时程序自己会排队执行一次 0x01（把机械臂带回
 *   待机位），那一次要不要也回应答？
 *     1 = 也回 ← 默认。上位机一上电就能收到一个 0x66，知道"机械臂已经回到
 *         待机位、可以开始发命令了"；也顺带解决"上位机一上电就发 0x01，
 *         但那个字节在单片机初始化完串口接收之前就丢了"导致收不到应答的问题。
 *     0 = 不回（只回应上位机真正发过的命令）
 * -------------------------------------------------------------------------- */
#define APP_DONE_REPORT_ENABLED 1
#define APP_DONE_REPORT_BYTE    0x66U
#define APP_DONE_REPORT_ON_BOOT 1

/* --------------------------------------------------------------------------
 * 任务超时保护
 * --------------------------------------------------------------------------
 * 一条命令从「被接收」开始计时，超过 APP_TASK_TIMEOUT_MS 还没做完就算超时。
 * 超时的时候**直接软复位重新开始**：
 *   1) 复位后重新初始化：舵机回上电角度、机械臂自动回待机位（0x01），
 *      并（默认）回一个 0x66 给上位机 —— 主机看到重启后的 0x66 就知道发生了复位
 *   2) 不回应答字节（超时本身不单独回，靠复位后的 0x66 体现）
 *
 * ⚠ 超时判定覆盖两种情况：
 *   - 正在动，超时还没走完（机械卡住 / 目标太远 / 推不动）
 *   - 命令排了队但一直没轮到执行（典型是电调一直没反馈）
 *
 * ⚠ 注意：复位后到重新建立控制之间有 MOTOR_START_DELAY_MS 的空白期
 *   （默认 5 秒），这段时间电机不受控。想让复位后更快恢复，把这个值调小。
 * -------------------------------------------------------------------------- */
#define APP_TASK_TIMEOUT_MS     30000U   /* 30 秒 */

/* ==========================================================================
 * 第 2 节  电机标定：方向 + 减速比【要重编】
 * --------------------------------------------------------------------------
 * 这一节搞错的话会出现「方向反了」「走的角度差 2.7 倍」这类很难查的问题，
 * 所以全工程只有这一份，别在别处再抄。
 * ========================================================================== */

/* M3508/C620 反馈的单圈编码器分辨率 */
#define MOTOR_ENCODER_COUNTS_PER_REV 8192L

/*
 * 大臂（CAN1，电调 ID1）
 *   方向标定：本机上 C620 的「正电流」对应机械视角的反方向，所以用 -1 取反。
 *             换电机/电调/接线后若方向又不对，只改这一个数。
 *   减速比  ：M3508 内置 3591:187 ≈ 19.203:1  ×  外接 36 行星 14:1  ≈ 268.84:1
 *             输出轴一圈 ≈ 8192 × 19.203 × 14 ≈ 2202378 个转子计数
 *             → 输出轴 1 度 ≈ 6118 个转子计数
 */
#define MOTOR_DIRECTION_SIGN (-1)
#define MOTOR_COUNTS_PER_OUTPUT_DEG 6118L

/*
 * 小臂（CAN1，电调 ID2）
 *   减速比  ：M3508 内置 3591:187 ≈ 19.203:1  ×  外接 36 行星 5.2:1  ≈ 99.86:1
 *             输出轴一圈 ≈ 8192 × 19.203 × 5.2 ≈ 818026 个转子计数
 *             → 输出轴 1 度 ≈ 2272 个转子计数
 *   ⚠ 大臂是 6118、小臂是 2272，两个数不一样，千万别混用。
 */
#define MOTOR_FOREARM_DIRECTION_SIGN (-1)
#define FOREARM_COUNTS_PER_OUTPUT_DEG 2272L

/* 「朝正方向的输出轴角度(度)」→ 带方向的转子计数偏移（表里的角度靠它换算） */
#define ARM_OFFSET_FROM_DEG(deg) \
    ((int32_t)(MOTOR_DIRECTION_SIGN) * (int32_t)(deg) * (int32_t)(MOTOR_COUNTS_PER_OUTPUT_DEG))
#define ARM_FOREARM_OFFSET_FROM_DEG(deg) \
    ((int32_t)(MOTOR_FOREARM_DIRECTION_SIGN) * (int32_t)(deg) * \
     (int32_t)(FOREARM_COUNTS_PER_OUTPUT_DEG))

/* ==========================================================================
 * 第 3 节  电机控制环参数【要重编】
 * --------------------------------------------------------------------------
 * 串级结构：位置环(P+I) → 速度环(PI) → C620 电流。
 *
 * ⚠ 位置环的增益/容差/阈值一律按「输出轴角度」标定，代码再用各轴自己的
 *   计数/度（大臂 6118、小臂 2272）换算成计数。这样两个轴的手感才一致；
 *   如果照抄同一份「计数」参数，小臂刚度会只有大臂的 1/2.69。
 * ========================================================================== */

/* 运动段最高转速（转子 rpm）。1000 转子rpm ≈ 大臂输出轴 22°/s、小臂 60°/s。
 * 想统一两轴的输出轴速度，大臂可以按 2.69 倍往上调。 */
#define MOTOR_MAX_TARGET_RPM         1000.0f

/* 加减速斜率：每个 1ms 控制周期允许的转速变化量(rpm)。
 * 4.0 即 4000 rpm/s，同时用于斜坡限幅和梯形减速曲线。 */
#define MOTOR_ACCEL_RPM_PER_TICK        4.0f
#define MOTOR_DECEL_RPM_PER_TICK        4.0f

/* ---- 位置外环（角度环）----
 * 必须有积分项：重载/重力下只有 P 的话，只能靠稳态位置误差换转矩，
 * 表现就是「停不到位 / 太重起不来」。 */
#define MOTOR_POSITION_KP_RPM_PER_OUT_DEG   490.0f   /* 刚度：调大更硬、太大易抖 */
#define MOTOR_POSITION_KI_RPM_PER_OUT_DEG     6.0f
#define MOTOR_POSITION_INTEGRAL_LIMIT       200.0f
#define MOTOR_HOLD_MAX_RPM                   30.0f   /* 保持阶段的转速上限 */
/* 到位容差（输出轴千分之一度）：80 = 0.080°（大臂 489 计数、小臂 182 计数）。
 * 两级减速箱静摩擦和回差都比较大，容差太小会永远判不到到位、卡在 MOVING 里磨。 */
#define MOTOR_POSITION_TOLERANCE_MILLIDEG      80L
#define MOTOR_SETTLE_SPEED_RPM               10.0f   /* 判到位还要求滤波转速小于这个 */

/* ---- 速度内环（1ms 离散 PI，输出就是 C620 电流命令值）----
 * M3508/C620 额定 20A 对应 16384；这里限流 8000 ≈ 9.8A。
 * ⚠ 大臂总减速比 268.84:1，输出扭矩被放大得很多，机构吃不住就往下调。 */
#define MOTOR_KP                      8.0f
#define MOTOR_KI_PER_TICK              0.002f
#define MOTOR_SPEED_FILTER_ALPHA       0.05f
#define MOTOR_CURRENT_LIMIT        8000.0f
#define MOTOR_INTEGRAL_LIMIT       4000.0f

/* ---- 持续旋转模式专用速度环（增益更大，保证可靠起转）---- */
#define MOTOR_SPIN_KP                 10.0f
#define MOTOR_SPIN_KI_PER_TICK         0.005f

/* ---- 起步补偿：静止且离目标还远时，先给一个方向正确的最小转矩克服静摩擦 ---- */
#define MOTOR_STARTUP_MIN_CURRENT       3000.0f
#define MOTOR_STARTUP_MAX_SPEED_RPM        5.0f
#define MOTOR_STARTUP_MIN_ERROR_MILLIDEG   7L   /* 0.007°：大臂 43 计数、小臂 16 计数 */

/* ---- 时序 ---- */
#define MOTOR_START_DELAY_MS       5000U   /* 首次反馈后延时这么久才开始接受目标 */
#define MOTOR_FEEDBACK_TIMEOUT_MS   100U   /* 反馈超过这么久没更新就判故障停机 */

/* ==========================================================================
 * 第 4 节  舵机参数【要重编】
 * --------------------------------------------------------------------------
 * 协议：标准航模舵机 50Hz / 20ms 周期，脉宽 0.5~2.5ms 对应 0~180°（中位 1.5ms）。
 *
 * PWM 通道与引脚（《RoboMaster 开发板 C 型用户手册》第 18 页）：
 *   TIM1_CH1 = PE9    TIM1_CH2 = PE11   TIM1_CH3 = PE13   TIM1_CH4 = PE14
 *   TIM8_CH1 = PC6    TIM8_CH2 = PI6    TIM8_CH3 = PI7
 * ⚠ TIM8_CH2/CH3 用的是 PI6/PI7 这组复用，不是常见的 PC7/PC8
 *   （C 板上 PC7 给了 DCMI_D1、PC8 给了 TIM3_CH3）。
 * ⚠ 这 7 路由电源网络 VCC_5V_M（24V 经板载降压）供电，
 *   **只插 USB 时舵机不会动**，必须给 C 板接 24V。
 *
 * 行程标定（每个舵机下限/上限角度与对应脉宽）在第 6 节的 servo_config[]。
 * ========================================================================== */
#define APP_SERVO_PWM_FREQ_HZ 50U              /* 别乱改，航模舵机只认 50Hz 左右 */
#define APP_SERVO_PULSE_NEUTRAL_US 1500U       /* 没被舵机占用的通道输出这个中位脉宽 */

/* 角度平滑速度：千分之一度 / 每 1ms 控制周期。
 * 500 = 0.5度/ms = 500度/秒（舵机本身一般也就 300~600度/秒，
 * 所以这里主要起「不要瞬间跳变」的作用，实际速度由舵机自己决定）。
 * ⚠ 千万不要在代码里写成 step = 本值/1000 这种整数除法 —— 会得到 0，
 *   表现就是「改了目标角度舵机却一直不动」。内部统一用千分之一度运算。 */
#define APP_SERVO_SLEW_MILLIDEG_PER_TICK 500L

/* ==========================================================================
 * 第 5 节  数据类型（表和变量用，一般不用动）
 * ========================================================================== */

/* C 板 7 路 PWM 输出通道（下标即硬件顺序，别改顺序） */
typedef enum {
    SERVO_CH_TIM1_CH1 = 0,   /* PE9  */
    SERVO_CH_TIM1_CH2,       /* PE11 */
    SERVO_CH_TIM1_CH3,       /* PE13 */
    SERVO_CH_TIM1_CH4,       /* PE14 */
    SERVO_CH_TIM8_CH1,       /* PC6  */
    SERVO_CH_TIM8_CH2,       /* PI6  */
    SERVO_CH_TIM8_CH3,       /* PI7  */
    SERVO_CH_COUNT
} ServoChannel;

/* 一个舵机的接线与行程标定，见 servo_config[] */
typedef struct {
    uint8_t channel;         /* 接在哪一路 PWM 上：SERVO_CH_xxx */
    int16_t min_deg;         /* ⚠ 机械安全下限（度）：机构实际能到的最小角度 */
    int16_t max_deg;         /* ⚠ 机械安全上限（度）：机构实际能到的最大角度 */
    int16_t pulse_min_us;    /* min_deg 对应的脉宽（微秒） */
    int16_t pulse_max_us;    /* max_deg 对应的脉宽（微秒） */
} ServoConfig;

/*
 * 一条姿态（一条串口命令）的完整定义，见 arm_poses[]。
 *
 * 角度直接用「度」写，正数 = 标定的正方向，基准是各自的上电位置；
 * 度 → 转子计数的换算（含两个轴不同的减速比）由代码统一做，这里不掺计数。
 *
 * 某条命令不需要动某个轴时，把那一格填 ARM_ANGLE_KEEP（= 该轴保持不动）。
 * 例：0x04 只动舵机 → 大臂、小臂都填 ARM_ANGLE_KEEP，first/second 都填 ARM_AXIS_NONE。
 */
typedef struct {
    int16_t arm_deg;        /* 大臂目标角度(度)；ARM_ANGLE_KEEP = 这条不动大臂 */
    int16_t forearm_deg;    /* 小臂目标角度(度)；ARM_ANGLE_KEEP = 这条不动小臂 */
    uint8_t first_axis;     /* 先动哪个轴：MOTOR_INDEX_ARM / MOTOR_INDEX_FOREARM / ARM_AXIS_NONE */
    uint8_t second_axis;    /* 后动哪个轴：另一个轴；ARM_AXIS_NONE = 这条只动一个轴（或不动臂） */
    int16_t servo_deg[APP_SERVO_COUNT];   /* 这条命令下三个舵机各自的角度(度) */
} ArmPose;

/* 「这条不动这个轴」的标记，填在 arm_deg / forearm_deg 上 */
#define ARM_ANGLE_KEEP ((int16_t)(-32768))

/* 「这条没有这个轴」的标记，填在 first_axis / second_axis 上 */
#define ARM_AXIS_NONE 0xFFU

/* 「本次动作哪个轴先动」的全局覆盖开关取值，见 arm_first_axis_mode */
typedef enum {
    ARM_FIRST_AXIS_AUTO    = 0,   /* 按 arm_poses[].first_axis 走（正常用这个） */
    ARM_FIRST_AXIS_ARM     = 1,   /* 强制所有动作都大臂先动 */
    ARM_FIRST_AXIS_FOREARM = 2    /* 强制所有动作都小臂先动 */
} ArmFirstAxisMode;

/* ==========================================================================
 * 第 6 节  运行时可调的表和变量
 * --------------------------------------------------------------------------
 * 定义（初值）都在 Core/Src/app_config.c，这里只做声明。
 * 它们都在 RAM 里、都是 volatile，所以能【在线】改：
 *   - 在 Ozone 的 watch 里按名字添加，直接改数值即可，不用重新烧录
 *   - 改完发一次对应命令就生效（舵机的 boot 角度要按一下复位才生效）
 * ========================================================================== */

/* ---- 姿态表：一条命令一行（0x01→[0] … 0x04→[3]）---- */
extern volatile ArmPose arm_poses[ARM_POSE_COUNT];

/* ---- 先动轴全局覆盖：0=AUTO 按表走 / 1=全部大臂先 / 2=全部小臂先 ----
 * 只在「这条命令两个轴都要动」时才有意义；只动一个轴或只动舵机时按表走。 */
extern volatile uint8_t arm_first_axis_mode;

/* ---- 舵机接线与行程标定：每个舵机一项 ---- */
extern volatile ServoConfig servo_config[APP_SERVO_COUNT];

/* ---- 上电初始角度（度）：上电/复位那一次生效，之后一直保持 ---- */
extern volatile int16_t servo_boot_deg_1;
extern volatile int16_t servo_boot_deg_2;
extern volatile int16_t servo_boot_deg_3;

/* ---- 运行状态（只读观察用）：指令角度 / 平滑后的实际输出角度 ---- */
extern volatile int16_t servo_target_deg[APP_SERVO_COUNT];
extern volatile int16_t servo_output_deg[APP_SERVO_COUNT];

/*
 * ---- 越界计数（只读观察用）：目标角度被机械范围削掉的次数 ----
 * 正常应该一直是 0。只要某个舵机这个数不为 0，就说明你某处（姿态表 / 上电角度 /
 * Ozone 里手改）填的角度超出了 servo_config[] 的 min_deg~max_deg，
 * 也就是「会顶到机械限位」的那个隐患。看一眼就知道该改哪个数。
 */
extern volatile uint16_t servo_clamped_count[APP_SERVO_COUNT];

/*
 * ---- 当前实际输出脉宽（微秒，只读观察用）----
 * 这是最后写进 TIM1 比较寄存器的值，也就是舵机真正收到的东西。
 * 它永远落在 servo_config[].pulse_min_us ~ pulse_max_us 之间（默认 500~2500）。
 * 位置型舵机收到这个区间内的脉宽只会转到对应角度然后停住，
 * 所以「一直盯着这个数在 500~2500 之间」就等于确认不会出现转 360° 的现象。
 */
extern volatile uint16_t servo_pulse_us[APP_SERVO_COUNT];

/*
 * ---- 上一次复位是不是「任务超时」引起的（只读观察用）----
 * 超时保护会直接软复位，复位后 RAM 全清零、什么线索都不剩。
 * 所以上电时读一次 RCC 的复位标志（软复位会置 SFTRSTF，只有掉电才清）：
 *   1 = 上一次是超时软复位（＝刚才有任务 30 秒没做完）
 *   0 = 正常上电（或上一次是看门狗/掉电等其它原因）
 * 在 Ozone 里看这个变量就知道"板子刚才为什么自己重启了"。
 */
extern volatile uint8_t arm_reset_by_timeout;

/* ---- 单电机调试模式的参数（按上面选中的 MOTOR_MODE 才存在）---- */
#if MOTOR_MODE == MOTOR_MODE_SPIN
extern volatile int16_t motor_spin_rpm;        /* 持续旋转目标转速(rpm)，符号=方向 */
#elif MOTOR_MODE == MOTOR_MODE_STEP
extern volatile int32_t motor_step_degrees;    /* 从当前位置朝正方向转多少度 */
#elif MOTOR_MODE == MOTOR_MODE_POS
extern volatile uint16_t motor_target_encoder; /* 目标单圈编码器值 0~8191 */
extern volatile uint16_t motor_turn_count;     /* 沿递增方向第几次到达该值 */
#endif

/* ==========================================================================
 * 第 7 节  X42S 步进方案（已停用，保留备用）
 * --------------------------------------------------------------------------
 * X42S 出厂默认：16 细分 → 3200 个脉冲 = 电机一圈（手册 1.5 / 5.6.2）
 * 通讯默认：115200 8N1、地址 1、固定校验 0x6B（手册 5.1）
 * 位置命令/位置反馈的单位都是 0.1°（电机侧，手册 5.3.x / 5.5.13）
 *
 * 外接 36 行星减速组 14:1 ⇒ 输出轴转 1 圈 = 电机转 14 圈
 *   输出轴 1° = 电机 14° = 140 个 0.1° 单位   （UART 位置命令用，精确）
 *   输出轴 1° = 3200 × 14 / 360 ≈ 124 个脉冲  （STEP/DIR 用，有取整误差）
 * ========================================================================== */
#define X42_STEPS_PER_MOTOR_REV 3200L
#define X42_GEAR_RATIO          14L
#define X42_MOTOR_TENTHS_PER_OUTPUT_DEG (10L * X42_GEAR_RATIO)
#define X42_STEPS_PER_OUTPUT_DEG ((X42_STEPS_PER_MOTOR_REV * X42_GEAR_RATIO) / 360L)

/* 小臂「朝正方向的输出轴角度(度)」→ X42 电机的 0.1° 位置单位 */
#define ARM_FOREARM_TENTHS_FROM_DEG(deg) \
    ((int32_t)(deg) * (int32_t)X42_MOTOR_TENTHS_PER_OUTPUT_DEG)

/* X42 位置反馈符号：读数变大 = 电机朝「方向 00」转。若整体跑反改成 (-1) */
#define X42_FEEDBACK_SIGN (1)

#endif
