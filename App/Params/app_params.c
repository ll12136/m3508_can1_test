/**
 * @file    app_params.c
 * @brief   ★ 唯一一份上机调试参数初值表 —— 改参数只改这个文件。
 *
 * 硬约束（RA-step-p3.md）：**纯重构**，搬家前后行为必须完全一致。
 * 每个数值都逐条抄自现有代码，并在字段后用「← 文件:行」注明出处，
 * 不许自己填 / 猜。
 */

#include "app_params.h"

App_Params_t g_params_all[2] =
{
    /* ==============================================================
     * [0] 红区 —— 原有初值表（逐字段注释保持不变；这就是"红区参数"）
     * ============================================================== */
    [0] =
{
    /* ===== 1. 关节电机（M3508 + C620，CAN1）===== */
    .can_id           = { 1U, 2U },              /* ← dvc_m3508.c:564（电机 0 -> ID1、电机 1 -> ID2）*/
    .ext_ratio        = { 14.0f, 5.2f },         /* ← dvc_m3508.h:55-56（dvc_m3508.c:594-596 乘内置比得 Gear_Ratio）*/
    .dir_sign         = { -1, +1 },              /* ← dvc_m3508.c:589（大臂 -1、小臂 +1）*/
    .ang_min_rad      = { -0.100f, -3.100f },    /* ← dvc_m3508.c:619,623（SetLimit 的 min）*/
    .ang_max_rad      = { 1.903f, 0.100f },      /* ← dvc_m3508.c:619,623（SetLimit 的 max）*/
    .pos_deadband_rad = { 0.017f, 0.052f },      /* ← dvc_m3508.c:637-638（大臂 1 度 / 小臂 3 度）*/
    .pos_bias_rad     = { 0.0f, 0.045f },        /* ← dvc_m3508.c:643（小臂实测多走 0.045）*/
    .hold_current     = { 0.0f, -400.0f },       /* ← dvc_m3508.c:661（大臂 0 自锁 / 小臂 -400 顶重力）*/
    .breakaway_up     = { 720.0f, 720.0f },      /* ← dvc_m3508.c:669（Break_Up）*/
    .breakaway_down   = { 720.0f, 300.0f },      /* ★ 小臂 720 → **300**（2026-10-15 治"下落时下多"）
                                                  * ← dvc_m3508.c:670（Break_Down = 朝 **ang 减小**方向，
                                                  *   对小臂就是**下落**方向）
                                                  * 为什么减小：前馈 720 与重力**同向**，等于往下多推一把
                                                  * —— 这正是 dvc_m3508.c:664 注释当年写的坑
                                                  *   "单一值 720 时抬升正常、回零过冲"，
                                                  *   并给了调法"回程过冲 -> 减小 Break_Down"。
                                                  * 取 300 = Adapt_Start 基线（ff 偏移=0）：下落方向
                                                  * **不额外加前馈**，需要多少由自适应 + 制动去给。
                                                  * 大臂仍 720：它减速比 268:1 自锁、方向相反，未发现问题。*/
    .ff_offset        = { 720.0f, 720.0f },      /* ⚠️ **仅登记、未接线**（2026-10-15 核实）：
                                                  * 实际生效的是 breakaway_up/down
                                                  * （App_Params_Apply → App_Motor_SetBreakaway）。
                                                  * 保留同值只为记录当年的现场 ff 值 720。*/
    .brake_zone_rad   = { 0.25f, 0.25f },        /* ← dvc_m3508.c:674（Brake_Zone）*/
    .brake_omega      = { 0.30f, 0.20f },        /* ★ 小臂 0.30 → **0.20**（2026-10-15）
                                                  * ← dvc_m3508.c:675（Brake_Omega）
                                                  * 更早进入制动：|err|<Brake_Zone 且 |ω| 超过它就拉。*/
    .brake_current    = { 400.0f, 400.0f },      /* ← dvc_m3508.c:687（Brake_Current，底噪）*/
    .brake_gain       = { 200.0f, 300.0f },      /* ★ 小臂 200 → **300**（2026-10-15）
                                                  * ← dvc_m3508.c:688（Brake_Gain）
                                                  * 速度越大制动力越大：ω=0.5 → 400+150=550（原 500）；
                                                  * 上限仍是 Brake_Current×3 = 1200。*/
    .adapt_on         = { 1U, 1U },              /* ← dvc_m3508.c:703（Adaptive_Enabled，默认开启）*/
    .adapt_start      = { 300.0f, 300.0f },      /* ← dvc_m3508.c:704（Adapt_Start）*/
    .adapt_max        = { 1400.0f, 1400.0f },    /* ← dvc_m3508.c:708（Adapt_Max，安全帽）*/
    .adapt_step       = { 1.5f, 1.5f },          /* ← dvc_m3508.c:709（Adapt_Step，1kHz 每拍加 1.5）*/
    .adapt_stall_ms   = { 3000.0f, 3000.0f },    /* ★ 原 1500 → **3000**（2026-10-15）
                                                  * ← dvc_m3508.c:719（Adapt_Climb_Max_Ms，停爬判据）
                                                  * 已接线（App_Params_Apply → App_Motor_SetAdaptStall），
                                                  * **运行时生效**。
                                                  * 为什么加大：小臂卡住时自适应补偿"连续爬 1.5s
                                                  * 没动就停爬"→ 卡住状态会**自我锁定**直到走位超时；
                                                  * 加长到 3s 给它更多机会顶过静摩擦。*/
    .slack_omega      = { 0.50f, 0.50f },        /* ← dvc_m3508.c:726（Slack_Omega）*/
    .slack_decay      = { 3.00f, 3.00f },        /* ← dvc_m3508.c:727（Slack_Decay）*/

    /* ===== 2. 位置环 PID（每关节一套）===== */
    .pid_kp           = { 6.0f, 6.0f },          /* ← dvc_m3508.c:762（PID_Angle，位置/角度环，两关节同值）*/
    .pid_ki           = { 0.0f, 0.0f },          /* ← dvc_m3508.c:762 */
    .pid_kd           = { 0.35f, 0.35f },        /* ← dvc_m3508.c:762 */
    .pid_kf           = { 0.0f, 0.0f },          /* ← dvc_m3508.c:763（K_F）*/
    .pid_out_max      = { 12.0f, 12.0f },        /* ← dvc_m3508.c:764（Out_Max，rad/s）*/
    .pid_i_out_max    = { 0.0f, 0.0f },          /* ← dvc_m3508.c:764（I_Out_Max）*/
    .pid_d_first      = { 1U, 1U },              /* ← dvc_m3508.c:767（PID_D_First_ENABLE）*/
    /* ===== 2b. 速度环 PID（每关节一套）===== */
    .pid_omega_kp        = { 120.0f, 120.0f },   /* ← dvc_m3508.c:773-774（PID_Omega K_P）*/
    .pid_omega_ki        = { 2.0f, 2.0f },       /* ← dvc_m3508.c:774（K_I）*/
    .pid_omega_kd        = { 0.0f, 0.0f },       /* ← dvc_m3508.c:774（K_D）*/
    .pid_omega_kf        = { 0.0f, 0.0f },       /* ← dvc_m3508.c:775（K_F）*/
    .pid_omega_i_out_max = { 2000.0f, 2000.0f }, /* ← dvc_m3508.c:776（I_Out_Max）*/
    .pid_omega_out_max   = { 2000.0f, 2000.0f }, /* ← dvc_m3508.c:776（Out_Max，≈12% 满量程）*/
    .pid_omega_d_first   = { 0U, 0U },          /* ← dvc_m3508.c:779（PID_D_First_DISABLE）*/

    /* ===== 3. 舵机（TIM1，50Hz，1 计数 = 1us）===== */
    .servo_min_us     = 500U,                    /* ← bsp_servo.c:21（SERVO_MIN_US）*/
    .servo_max_us     = 2500U,                   /* ← bsp_servo.c:22（SERVO_MAX_US）*/
    .servo_range_deg  = 270.0f,                  /* ← bsp_servo.c:44-46（三通道统一 270 度）*/
    .servo_center_us  = { 1500U, 1500U, 1500U }, /* ← bsp_servo.c:44-46（center_us）*/
    .servo_boot_deg   = { 143.0f, 168.0f, 54.0f }, /* ← app_do.c:52-54（s_step_boot[] 上电归位表，
                                                   * 按通道索引：腕 CH1=143° / 前爪 CH2=168° / 后爪 CH3=54°；
                                                   * 后爪 54° ≠ 松手位 130°，必须写明；
                                                   * 前爪写 0 表示取 app_grip 的松手位 168.5）。 */

    /* ===== 4. 腕关节联动 ===== */
    .wrist_k1          = -1.0f,                  /* ← app_wrist.c:63（WRIST_K1_DEFAULT）*/
    .wrist_k2          = -1.0f,                  /* ← app_wrist.c:64（WRIST_K2_DEFAULT）*/
    .wrist_bias_deg    = 143.0f,                 /* ← app_wrist.c:71（WRIST_BIAS_DEG_DEFAULT，折叠位腕角）*/
    .wrist_gain        = 1.0f,                   /* ← app_wrist.c:106（App_Wrist_Init 置满增益，
                                                  * enabled=0 时不动作，开的瞬间即完整补偿）*/
    .wrist_auto_enable = 0U,                     /* ← app_wrist.c:88（WRIST_AUTO_ENABLE）、app_wrist.c:107（Init 置 0）*/

    /* ===== 5. 夹爪 ===== */
    .grip_front_rest_deg  = 168.5f,             /* ← app_grip.c:59（前爪松手，角度制）*/
    .grip_front_close_deg = 202.5f,             /* ← app_grip.c:59（前爪夹取，角度制）*/
    .grip_rear_rest_deg   = 130.0f,             /* ← app_grip.c:63（后爪收起/松手，角度制）*/
    .grip_rear_close_deg  = 162.0f,             /* ← app_grip.c:63（后爪夹取，角度制）*/
    .grip_front_loose_deg = 180.0f,             /* ← RA5 App/App/app_grip.c 的 s_grip[] 第 5 字段（loose_deg）*/
    .grip_rear_loose_deg  = 140.0f,             /* ← RA5 App/App/app_grip.c 的 s_grip[] 第 5 字段（loose_deg）*/
    .grip_strike_us   = { 220.0f, 150.0f },      /* ← app_grip.c:59,63（strike_deg 初值，角度制，
                                                  * 代码中无对应脉宽标定值）*/
    .grip_tap_out_ms  = 250U,                    /* ← app_grip.c:79（GRIP_TAP_OUT_MS）*/
    .grip_tap_hit_ms  = 200U,                    /* ← app_grip.c:80（GRIP_TAP_HIT_MS）*/
    .grip_tap_back_ms = 50U,                     /* ← app_grip.c:81（GRIP_TAP_BACK_MS）*/

    /* ===== 6. 运动学（平面 2 连杆）===== */
    .kin_l1        = 240.0f,                     /* ← alg_kinematics.h:36（KIN_DEFAULT_L1，mm）*/
    .kin_l2        = 273.0f,                     /* ← alg_kinematics.h:37（KIN_DEFAULT_L2，mm）*/
    .kin_l3        = 65.0f,                      /* ← alg_kinematics.h:38（KIN_DEFAULT_L3，mm）*/
    .kin_t1_offset = 2.8258f,                    /* ← alg_kinematics.h:92（KIN_DEFAULT_T1_OFFSET，161.91°，rad）*/
    .kin_phi_offset = (-2.7328f),                /* ← alg_kinematics.h:93（KIN_DEFAULT_PHI_OFFSET，-156.58°，rad）*/
    .kin_t1_sign   = (-1.0f),                    /* ← alg_kinematics.h:130（KIN_DEFAULT_T1_SIGN）*/
    .kin_t2_sign   = (-1.0f),                    /* ← alg_kinematics.h:139（KIN_DEFAULT_T2_SIGN）*/

    /* ===== 7. 调试开关与节拍 ===== */
    .motor_enable_on_boot = 0U,                  /* ← app_motor.c:18（s_enabled 默认关闭：上电不输出电流）*/
    .console_log_on = 0U,                        /* ← app_console.c:62（s_log_on = 0U，默认关，免得冲散命令输出）*/
    .report_enable = 1U,                         /* ← freertos.c:224（armCommTask 每 5ms 无条件调用
                                                  * App_Report_TaskLoop，上报循环常开）；实际打印另受
                                                  * log 开关门控（app_report.c:33），即上电默认无周期输出 */
    .report_period_ms = 1000U,                   /* ← app_report.h:19（APP_REPORT_PERIOD_MS）
                                                  * 当前仍由编译期宏控制，待后续改造为运行时 */
    .comm_tick_ms = 5U,                          /* ← app_comm.c:34（COMM_TICK_MS）
                                                  * 当前仍由编译期宏控制，待后续改造为运行时 */
    .comm_interbyte_timeout_ms = 20U,            /* ← bsp_comm.c:67（COMM_INTERBYTE_TIMEOUT_MS）
                                                  * 当前仍由编译期宏控制，待后续改造为运行时 */
    .comm_dup_window_ms = 500U,                  /* ← app_comm.c:42（COMM_DUP_WINDOW_MS）
                                                  * 当前仍由编译期宏控制，待后续改造为运行时 */
    .do_tick_ms = 10U,                           /* ← app_do.c:277（DO_TICK_MS）
                                                  * 当前仍由编译期宏控制，待后续改造为运行时 */
    .do_en_settle_ms = 200U,                     /* ← app_do.c:275（DO_EN_SETTLE_MS）
                                                  * 当前仍由编译期宏控制，待后续改造为运行时 */
    .do_arm_timeout_ms = 20000U,                 /* ← app_do.c:276（DO_ARM_TIMEOUT_MS）
                                                  * 当前仍由编译期宏控制，待后续改造为运行时 */
    .kin_ticks_per_step = 5U,                    /* ← app_kin.c:208（KIN_TRAJ_TICKS_PER_STEP）
                                                  * 当前仍由编译期宏控制，待后续改造为运行时 */
    .prog_ticks_per_step = 5U,                   /* ← app_prog.c:48（PROG_TICKS_PER_STEP）
                                                  * 当前仍由编译期宏控制，待后续改造为运行时 */
    .prog_settle_timeout_ms = 8000U,             /* ★ 原 5000 → **8000**（2026-10-15）
                                                  * ← app_prog.c（原 PROG_SETTLE_TIMEOUT_MS）
                                                  * **已接线**：app_prog 现在直接读本字段
                                                  * （运行时生效；配合 pos_retry_max 最多重跑 3 次）。
                                                  * 为什么加大：小臂行程大（0→-1.725 rad）且抗重力，
                                                  * 5s 内走不完最后十几度就被判超时中止。*/
    .jog_default_ms = 5000U,                     /* ← app_motor.c:35（APP_JOG_DEFAULT_MS）
                                                  * 当前仍由编译期宏控制，待后续改造为运行时 */
    .pos_retry_max = 3U,                         /* ★ 未到位时"重新跑到目标位置"的次数上限
                                                  * （走位/归零用 App_Motor_IsPosArrived() 判到位；
                                                  *  0 = 不重试。当前由 app_prog/app_do 直接读）*/
    /* ---- 7. 视觉跟随（慢速球够用；抖就调小 Vmax）---- */
    .track_vmax_mm_s = 60.0f,                    /* ★ 跟随限速 mm/s */
    .track_stale_ms  = 200U,                     /* ★ 200ms 没有新目标 ⇒ 停住 */
    .track_end_dir_rad = (-1.5707963f),          /* ★ 跟随期间末端指向：-90° = 垂直向下（俯视抓球）*/
    .track_descend_mm = 0.0f,                    /* ★ 0x0E「垂直下落抓取」的默认下落深度（mm）
                                                  * ⚠️ **0 = 未指定（待补充：现场实测值）**。
                                                  * 帧内 A1/A2 给了深度就优先用帧里的；
                                                  * 两者都是 0 -> 0x0E 回 ERR_EXEC，
                                                  * 绝不会拿一个猜的深度往下扎。*/
    .track_step_mm = 0.0f,                       /* ★ 0x24「单步平移」的**每步距离**（mm）
                                                  * ⚠️ **0 = 未指定（待补充：现场值，建议先 3~5mm）**。
                                                  * 香橙派只发"方向 + 步数"，位移 = 步数 × 本值；
                                                  * 0 时 0x24 回绝（只提示一次，不刷屏）。*/
    },
    /* [1] 蓝区：开机由 App_Params_InitZones() 复制 [0] 再叠加覆盖
     *     （不在这里写初值，避免两份表不同步） */
};

/* ==================================================================
 * 红/蓝区切换（详见 app_params.h 顶部说明）
 * ================================================================== */
volatile uint8_t g_app_zone = 0U;   /* 缺省红区 */

/**
 * 蓝区与红区**不同的字段**写在这里（其余自动与红区相同）。
 * 目前为空 = 蓝区暂与红区完全一致；需要区分时逐条打开即可，例如：
 *     App_Params_t *b = &g_params_all[1];
 *     b->pid_kp[0] = 12.0f;
 *     b->servo_boot_deg[1] = 160.0f;
 */
static void params_blue_overrides(void)
{
    App_Params_t *b = &g_params_all[1];
    (void)b;   /* ★ 尚无蓝区专属值 */
}

void App_Params_InitZones(void)
{
    g_params_all[1] = g_params_all[0];   /* 蓝区先整份复制红区 */
    params_blue_overrides();             /* 再叠加蓝区覆盖项 */
    g_app_zone = 0U;
}

uint8_t App_Params_SetZone(uint8_t zone)
{
    uint8_t z = (zone != 0U) ? 1U : 0U;

    if (z == g_app_zone)
    {
        return 0U;
    }
    g_app_zone = z;
    return 1U;
}

uint8_t App_Params_GetZone(void)
{
    return g_app_zone;
}

const char *App_Params_ZoneName(void)
{
    return (g_app_zone == 0U) ? "RED" : "BLUE";
}
